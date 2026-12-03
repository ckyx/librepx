#include "BpxRevolutionAlgo.h"

#include "BpxCircle3d.h"
#include "BpxCurve2d.h"
#include "BpxLine2d.h"
#include "BpxMath.h"
#include "BpxPlaneSurface.h"
#include "BpxProfilePlaneAlgo.h"
#include "BpxRevolutionSurface.h"
#include "BpxRotatedCurve3d.h"
#include "BpxTpCoEdge.h"
#include "BpxTpEdge.h"
#include "BpxTpFace.h"
#include "BpxTpGraph.h"
#include "BpxTpIndex.h"
#include "BpxTpShell.h"
#include "BpxTpSolid.h"
#include "BpxTpStorage.h"
#include "BpxTpVertex.h"
#include "BpxTpWire.h"

#include <cmath>
#include <cstddef>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>
#include "BpxNs.h"

namespace BpxNsAlgorithms
{

using namespace BpxNsMath;

namespace
{

constexpr double kPi = 3.141592653589793238462643383279502884;
constexpr double kTwoPi = 2.0 * kPi;

BpxOrientation Opposite(BpxOrientation orientation)
{
    return orientation == BpxOrientation::Forward
        ? BpxOrientation::Reversed
        : BpxOrientation::Forward;
}

/**
 * @brief 一次旋转建模的共享上下文
 * @details 起始角、终止角各一套顶点/边，按源实体地址去重；整周时终止角
 *          复用起始角的边（接缝边同一条正反各一次）。
 */
struct RevolutionContext
{
    RevolutionContext(
        BpxTpStorage& storage,
        const BpxPoint3d& axisOrigin,
        const BpxVector3d& axis,
        double angle,
        bool fullTurn,
        double tolerance)
        : Storage(storage)
        , AxisOrigin(axisOrigin)
        , Axis(axis)
        , Angle(angle)
        , FullTurn(fullTurn)
        , Tolerance(tolerance)
    {
    }

    BpxTpStorage& Storage;
    BpxPoint3d AxisOrigin;
    BpxVector3d Axis;
    double Angle;
    bool FullTurn;
    double Tolerance;

    std::unordered_map<const BpxTpVertex*, BpxHandle<BpxTpVertex>> StartVertices;
    std::unordered_map<const BpxTpVertex*, BpxHandle<BpxTpVertex>> EndVertices;
    std::unordered_map<const BpxTpVertex*, BpxHandle<BpxTpEdge>> RingEdges;
    std::unordered_map<const BpxTpEdge*, BpxHandle<BpxTpEdge>> StartEdges;
    std::unordered_map<const BpxTpEdge*, BpxHandle<BpxTpEdge>> EndEdges;

    std::vector<BpxHandle<BpxTpFace>> SideFaces;
};

BpxPoint3d RevolvePoint(
    const RevolutionContext& context,
    const BpxPoint3d& point,
    double angle)
{
    if (angle == 0.0)
    {
        return point;
    }

    return RotatePoint(point, context.AxisOrigin, context.Axis, angle);
}

BpxHandle<BpxTpVertex> GetStartVertex(
    RevolutionContext& context,
    const BpxTpVertex& source)
{
    const auto found = context.StartVertices.find(&source);

    if (found != context.StartVertices.end())
    {
        return found->second;
    }

    BpxTpVertex& vertex =
        context.Storage.CreateVertex(source.Point());
    BpxHandle<BpxTpVertex> handle(&vertex);
    context.StartVertices.emplace(&source, handle);
    return handle;
}

BpxHandle<BpxTpVertex> GetEndVertex(
    RevolutionContext& context,
    const BpxTpVertex& source)
{
    if (context.FullTurn)
    {
        return GetStartVertex(context, source);
    }

    const auto found = context.EndVertices.find(&source);

    if (found != context.EndVertices.end())
    {
        return found->second;
    }

    BpxTpVertex& vertex = context.Storage.CreateVertex(
        RevolvePoint(context, source.Point(), context.Angle));
    BpxHandle<BpxTpVertex> handle(&vertex);
    context.EndVertices.emplace(&source, handle);
    return handle;
}

/// 起始角上的轮廓边：几何不变，只是复制进新图
BpxHandle<BpxTpEdge> GetStartEdge(
    RevolutionContext& context,
    const BpxTpEdge& source)
{
    const auto found = context.StartEdges.find(&source);

    if (found != context.StartEdges.end())
    {
        return found->second;
    }

    BpxHandle<BpxCurve3d> curve = source.Curve().Clone();

    if (curve.IsNull())
    {
        throw std::invalid_argument(
            "BpxRevolutionAlgo: failed to clone profile curve");
    }

    BpxTpEdge& edge = context.Storage.CreateEdge(
        std::move(curve),
        GetStartVertex(context, source.StartVertex()),
        GetStartVertex(context, source.EndVertex()),
        source.FirstParameter(),
        source.LastParameter(),
        source.Orientation(),
        source.LinearTolerance());

    BpxHandle<BpxTpEdge> handle(&edge);
    context.StartEdges.emplace(&source, handle);
    return handle;
}

/// 终止角上的轮廓边；整周时与起始边是同一条（接缝）
BpxHandle<BpxTpEdge> GetEndEdge(
    RevolutionContext& context,
    const BpxTpEdge& source)
{
    if (context.FullTurn)
    {
        return GetStartEdge(context, source);
    }

    const auto found = context.EndEdges.find(&source);

    if (found != context.EndEdges.end())
    {
        return found->second;
    }

    BpxHandle<BpxCurve3d> curve =
        BpxMakeHandle<BpxRotatedCurve3d>(
            source.Curve(), context.AxisOrigin, context.Axis,
            context.Angle);

    BpxTpEdge& edge = context.Storage.CreateEdge(
        std::move(curve),
        GetEndVertex(context, source.StartVertex()),
        GetEndVertex(context, source.EndVertex()),
        source.FirstParameter(),
        source.LastParameter(),
        source.Orientation(),
        source.LinearTolerance());

    BpxHandle<BpxTpEdge> handle(&edge);
    context.EndEdges.emplace(&source, handle);
    return handle;
}

/**
 * @brief 轮廓顶点绕轴转出的环边
 * @details 顶点落在轴上（半径≈0）时没有环边，返回空句柄——这就是球的极点。
 */
BpxHandle<BpxTpEdge> GetRingEdge(
    RevolutionContext& context,
    const BpxTpVertex& source)
{
    const auto found = context.RingEdges.find(&source);

    if (found != context.RingEdges.end())
    {
        return found->second;
    }

    const BpxVector3d relative =
        VectorBetween(context.AxisOrigin, source.Point());
    const double axial = Dot(relative, context.Axis);
    const BpxVector3d radial = Add(relative, context.Axis * (-axial));
    const double radius = radial.Length();

    if (radius <= context.Tolerance)
    {
        context.RingEdges.emplace(&source, BpxHandle<BpxTpEdge>());
        return {};
    }

    const BpxPoint3d center = context.AxisOrigin + context.Axis * axial;
    const BpxVector3d xDirection = radial.Normalized();

    BpxHandle<BpxCircle3d> circle = BpxMakeHandle<BpxCircle3d>(
        center, context.Axis, xDirection, radius);

    BpxTpEdge* edge = nullptr;

    if (context.FullTurn)
    {
        BpxHandle<BpxTpVertex> vertex =
            GetStartVertex(context, source);
        edge = &context.Storage.CreateEdge(
            circle, *vertex, *vertex, 0.0, kTwoPi,
            BpxOrientation::Forward, context.Tolerance);
    }
    else
    {
        BpxHandle<BpxTpVertex> start =
            GetStartVertex(context, source);
        BpxHandle<BpxTpVertex> end =
            GetEndVertex(context, source);
        edge = &context.Storage.CreateEdge(
            circle, *start, *end, 0.0, context.Angle,
            BpxOrientation::Forward, context.Tolerance);
    }

    BpxHandle<BpxTpEdge> handle(edge);
    context.RingEdges.emplace(&source, handle);
    return handle;
}

/// 侧面：轮廓边转出的旋转曲面，环边补两侧边界；端点落在轴上时该侧缺一条边
BpxHandle<BpxTpFace> CreateSideFace(
    RevolutionContext& context,
    const BpxTpCoEdge& source,
    BpxOrientation orientation)
{
    const BpxTpEdge& sourceEdge = source.GetEdge();

    BpxHandle<BpxTpEdge> start = GetStartEdge(context, sourceEdge);
    BpxHandle<BpxTpEdge> end = GetEndEdge(context, sourceEdge);

    BpxHandle<BpxTpEdge> ringStart =
        GetRingEdge(context, source.StartVertex());
    BpxHandle<BpxTpEdge> ringEnd =
        GetRingEdge(context, source.EndVertex());

    BpxTpWire& wire = context.Storage.CreateWire();
    BpxHandle<BpxTpWire> wireHandle(&wire);

    context.Storage.AddCoEdge(
        wire, context.Storage.CreateCoEdge(start, source.Orientation()));

    if (!ringEnd.IsNull())
    {
        context.Storage.AddCoEdge(
            wire, context.Storage.CreateCoEdge(
                      *ringEnd, BpxOrientation::Forward));
    }

    context.Storage.AddCoEdge(
        wire, context.Storage.CreateCoEdge(
                  end, Opposite(source.Orientation())));

    if (!ringStart.IsNull())
    {
        context.Storage.AddCoEdge(
            wire, context.Storage.CreateCoEdge(
                      *ringStart, BpxOrientation::Reversed));
    }

    BpxHandle<BpxSurface3d> surface =
        BpxMakeHandle<BpxRevolutionSurface>(
            sourceEdge.Curve(), context.AxisOrigin, context.Axis);

    BpxTpFace& face = context.Storage.CreateFace(
        std::move(surface), wireHandle, orientation);

    return BpxHandle<BpxTpFace>(&face);
}

/// 环的绕向法向（Newell），用于判断侧面朝向
BpxVector3d LoopNormal(const BpxTpWire& wire)
{
    BpxVector3d normal(0.0, 0.0, 0.0);

    for (std::size_t index = 0; index < wire.CoEdgeCount(); ++index)
    {
        const BpxTpCoEdge& coEdge = wire.GetCoEdge(index);
        const BpxTpEdge& edge = coEdge.GetEdge();
        const bool sameSense =
            coEdge.Orientation() == edge.Orientation();
        const double from =
            sameSense ? edge.FirstParameter() : edge.LastParameter();
        const double to =
            sameSense ? edge.LastParameter() : edge.FirstParameter();

        const BpxPoint3d a = edge.Curve().Value(from);
        const BpxPoint3d b = edge.Curve().Value(to);

        normal = Add(normal,
                     BpxVector3d((a.Y() - b.Y()) * (a.Z() + b.Z()),
                                 (a.Z() - b.Z()) * (a.X() + b.X()),
                                 (a.X() - b.X()) * (a.Y() + b.Y())));
    }

    return normal;
}

/// 从轮廓上取一个不在轴上的采样点，用于端盖/侧面朝向判断
BpxPoint3d LoopSamplePoint(const BpxTpWire& wire)
{
    for (std::size_t index = 0; index < wire.CoEdgeCount(); ++index)
    {
        const BpxTpEdge& edge = wire.GetCoEdge(index).GetEdge();
        return edge.Curve().Value(edge.FirstParameter());
    }

    throw std::invalid_argument(
        "BpxRevolutionAlgo: profile loop has no sample point");
}

/// 整周开口链（球的经线）没有环绕向，按「法向是否背离轴」定朝向
BpxOrientation OpenChainOrientation(
    const BpxTpWire& wire,
    const BpxRevolutionSurface& surface,
    const BpxPoint3d& axisOrigin,
    const BpxVector3d& axis)
{
    const BpxTpEdge& edge = wire.GetCoEdge(0).GetEdge();
    const double parameter = edge.FirstParameter();
    const BpxPoint3d point = edge.Curve().Value(parameter);

    const BpxVector3d relative = VectorBetween(axisOrigin, point);
    const double axial = Dot(relative, axis);
    const BpxVector3d radial = Add(relative, axis * (-axial));

    const BpxVector3d normal = surface.Normal(parameter, 0.0);

    return Dot(normal, radial) >= 0.0
        ? BpxOrientation::Forward
        : BpxOrientation::Reversed;
}

BpxHandle<BpxPlaneSurface> MakeCapPlane(
    const BpxProfilePlane& plane,
    const RevolutionContext& context,
    double angle)
{
    if (angle == 0.0)
    {
        return BpxMakeHandle<BpxPlaneSurface>(
            plane.Origin, plane.UDirection, plane.VDirection);
    }

    return BpxMakeHandle<BpxPlaneSurface>(
        RevolvePoint(context, plane.Origin, angle),
        RotateVector(plane.UDirection, context.Axis, angle),
        RotateVector(plane.VDirection, context.Axis, angle));
}

/// 端盖在 angle 处的线框：该角度上的一套轮廓副本
BpxHandle<BpxTpWire> MakeCapWire(
    RevolutionContext& context,
    const BpxTpWire& source,
    bool atEnd)
{
    BpxTpWire& wire = context.Storage.CreateWire();
    BpxHandle<BpxTpWire> handle(&wire);

    for (std::size_t index = 0; index < source.CoEdgeCount(); ++index)
    {
        const BpxTpCoEdge& coEdge = source.GetCoEdge(index);
        BpxHandle<BpxTpEdge> edge = atEnd
            ? GetEndEdge(context, coEdge.GetEdge())
            : GetStartEdge(context, coEdge.GetEdge());

        context.Storage.AddCoEdge(
            wire, context.Storage.CreateCoEdge(edge, coEdge.Orientation()));
    }

    return handle;
}

/// 端盖朝向：起始端朝 -v，终止端朝 +v（v 是旋转角方向）
BpxOrientation CapOrientation(
    const BpxPlaneSurface& plane,
    const BpxPoint3d& sample,
    const BpxPoint3d& axisOrigin,
    const BpxVector3d& axis,
    bool atEnd)
{
    const BpxVector3d relative = VectorBetween(axisOrigin, sample);
    const double axial = Dot(relative, axis);
    const BpxVector3d radial = Add(relative, axis * (-axial));

    const BpxVector3d sweep = axis.Cross(radial);

    return Dot(plane.NormalDirection(), atEnd ? sweep : sweep * (-1.0)) >= 0.0
        ? BpxOrientation::Forward
        : BpxOrientation::Reversed;
}

std::vector<const BpxTpWire*> CollectLoops(
    const BpxShape& profile)
{
    const BpxShapeType type = profile.ShapeType();

    if (type == BpxShapeType::Face || type == BpxShapeType::Wire)
    {
        BpxProfileLoops loops = BpxProfilePlaneAlgo::ExtractLoops(profile);
        std::vector<const BpxTpWire*> result;
        result.push_back(loops.Outer);

        for (const BpxTpWire* inner : loops.Inner)
        {
            result.push_back(inner);
        }

        return result;
    }

    throw std::invalid_argument(
        "BpxRevolutionAlgo: profile must be a wire or a face");
}

BpxHandle<BpxShape> BuildRevolution(
    const BpxShape& profile,
    const BpxPoint3d& axisOrigin,
    const BpxVector3d& axisDirection,
    double angleRadians)
{
    BpxVector3d axis = axisDirection.Normalized();
    const bool fullTurn = BpxRevolutionAlgo::IsFullTurn(angleRadians);

    if (angleRadians <= 0.0 || angleRadians > kTwoPi + 1.0e-9)
    {
        throw std::invalid_argument(
            "BpxRevolutionAlgo: angle must be in (0, 2π]");
    }


    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();
    BpxTpStorage& storage = graph->Storage();
    RevolutionContext context(storage, axisOrigin, axis,
                              fullTurn ? kTwoPi : angleRadians,
                              fullTurn, storage.Tolerance().linear);

    BpxOrientation outerSide = BpxOrientation::Forward;
    const BpxTpWire* outerLoop = nullptr;
    std::vector<BpxHandle<BpxTpFace>> sideFaces;
    std::vector<const BpxTpWire*> innerLoops;
    std::optional<BpxProfilePlane> plane;

    // 开口链（球的经线）只支持整周
    bool isOpenChain = false;

    if (profile.ShapeType() == BpxShapeType::Wire)
    {
        const BpxTpWire* wire = static_cast<const BpxTpWire*>(profile.Get());
        isOpenChain = !wire->IsClosed();

        if (isOpenChain)
        {
            if (!fullTurn)
            {
                throw std::invalid_argument(
                    "BpxRevolutionAlgo: an open profile requires a full turn");
            }

            const double startRadius = [&]() {
                const BpxPoint3d point =
                    wire->GetCoEdge(0).StartVertex().Point();
                const BpxVector3d relative =
                    VectorBetween(axisOrigin, point);
                const double axial = Dot(relative, axis);
                return Add(relative, axis * (-axial)).Length();
            }();

            const double endRadius = [&]() {
                const std::size_t lastIndex = wire->CoEdgeCount() - 1;
                const BpxPoint3d point =
                    wire->GetCoEdge(lastIndex).EndVertex().Point();
                const BpxVector3d relative =
                    VectorBetween(axisOrigin, point);
                const double axial = Dot(relative, axis);
                return Add(relative, axis * (-axial)).Length();
            }();

            if (startRadius > storage.Tolerance().linear ||
                endRadius > storage.Tolerance().linear)
            {
                throw std::invalid_argument(
                    "BpxRevolutionAlgo: open profile must end on the axis");
            }

            outerLoop = wire;
            BpxHandle<BpxRevolutionSurface> probe =
                BpxMakeHandle<BpxRevolutionSurface>(
                    wire->GetCoEdge(0).GetEdge().Curve(),
                    axisOrigin, axis);
            outerSide = OpenChainOrientation(
                *wire, *probe, axisOrigin, axis);

            for (std::size_t index = 0; index < wire->CoEdgeCount(); ++index)
            {
                sideFaces.push_back(CreateSideFace(
                    context, wire->GetCoEdge(index), outerSide));
            }
        }
    }

    if (!isOpenChain)
    {
        plane = BpxProfilePlaneAlgo::AnalyzePlanar(profile);
        const std::vector<const BpxTpWire*> loops = CollectLoops(profile);
        outerLoop = loops.front();
        innerLoops.assign(loops.begin() + 1, loops.end());

        const BpxVector3d outerNormal = LoopNormal(*outerLoop);
        outerSide = Dot(outerNormal, axis) >= 0.0
            ? BpxOrientation::Forward
            : BpxOrientation::Reversed;
        const BpxOrientation innerSide = Opposite(outerSide);

        for (std::size_t index = 0; index < outerLoop->CoEdgeCount(); ++index)
        {
            sideFaces.push_back(CreateSideFace(
                context, outerLoop->GetCoEdge(index), outerSide));
        }

        for (const BpxTpWire* inner : innerLoops)
        {
            for (std::size_t index = 0; index < inner->CoEdgeCount(); ++index)
            {
                sideFaces.push_back(CreateSideFace(
                    context, inner->GetCoEdge(index), innerSide));
            }
        }
    }

    BpxTpShell& shell = storage.CreateShell();
    BpxHandle<BpxTpShell> shellHandle(&shell);

    for (const BpxHandle<BpxTpFace>& face : sideFaces)
    {
        storage.AddFace(shell, *face);
    }

    if (!fullTurn)
    {
        const BpxPoint3d sample = LoopSamplePoint(*outerLoop);

        BpxHandle<BpxPlaneSurface> startPlane =
            MakeCapPlane(*plane, context, 0.0);
        BpxHandle<BpxPlaneSurface> endPlane =
            MakeCapPlane(*plane, context, context.Angle);

        BpxTpFace& startFace = storage.CreateFace(
            startPlane,
            MakeCapWire(context, *outerLoop, false),
            CapOrientation(*startPlane, sample, axisOrigin, axis, false));
        BpxTpFace& endFace = storage.CreateFace(
            endPlane,
            MakeCapWire(context, *outerLoop, true),
            CapOrientation(*endPlane,
                           RevolvePoint(context, sample, context.Angle),
                           axisOrigin, axis, true));

        for (const BpxTpWire* inner : innerLoops)
        {
            storage.AddInnerWire(
                startFace, *MakeCapWire(context, *inner, false));
            storage.AddInnerWire(
                endFace, *MakeCapWire(context, *inner, true));
        }

        storage.AddFace(shell, startFace);
        storage.AddFace(shell, endFace);
    }

    BpxTpSolid& solid = storage.CreateSolid(shellHandle);

    BpxTpIndex& index = graph->Index();
    index.Rebuild(shell);

    if (!index.IsClosedManifoldShell(shell))
    {
        throw std::invalid_argument(
            "BpxRevolutionAlgo: result is not a closed manifold shell");
    }

    return BpxMakeHandle<BpxShape>(std::move(graph), &solid);
}

}  // namespace

bool BpxRevolutionAlgo::IsFullTurn(double angleRadians) noexcept
{
    return std::isfinite(angleRadians) &&
        std::abs(std::abs(angleRadians) - kTwoPi) <= 1.0e-9;
}

BpxHandle<BpxShape> BpxRevolutionAlgo::Profile(
    const BpxShape& profile,
    const BpxPoint3d& axisOrigin,
    const BpxVector3d& axisDirection,
    double angleRadians)
{
    if (!IsFinite(axisOrigin))
    {
        throw std::invalid_argument(
            "BpxRevolutionAlgo: axis origin is not finite");
    }

    if (!IsFinite(axisDirection) ||
        axisDirection.Length() <= kMinimumLength)
    {
        throw std::invalid_argument(
            "BpxRevolutionAlgo: axis direction must be finite and non-zero");
    }

    if (!std::isfinite(angleRadians))
    {
        throw std::invalid_argument(
            "BpxRevolutionAlgo: angle must be finite");
    }

    return BuildRevolution(profile, axisOrigin, axisDirection,
                           angleRadians);
}

}  // namespace BpxNsAlgorithms
