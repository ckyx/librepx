#include "BpxExtrudeAlgo.h"

#include "BpxMath.h"
#include "BpxCircle2d.h"
#include "BpxCircle3d.h"
#include "BpxCurve2d.h"
#include "BpxLine2d.h"
#include "BpxLine3d.h"
#include "BpxLinearSweepSurface.h"
#include "BpxPlaneSurface.h"
#include "BpxPoint2d.h"
#include "BpxProfilePlaneAlgo.h"
#include "BpxTpCoEdge.h"
#include "BpxTpEdge.h"
#include "BpxTpFace.h"
#include "BpxTpIndex.h"
#include "BpxTpShell.h"
#include "BpxTpSolid.h"
#include "BpxTpStorage.h"
#include "BpxTpVertex.h"
#include "BpxTpWire.h"
#include "BpxTranslatedCurve3d.h"

#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <unordered_map>
#include <utility>
#include <vector>
#include "BpxNs.h"

namespace BpxNsAlgorithms
{

namespace
{
BpxOrientation Opposite(BpxOrientation orientation)
{
    return orientation == BpxOrientation::Forward
        ? BpxOrientation::Reversed
        : BpxOrientation::Forward;
}

/**
 * @brief 一次拉伸构建的共享上下文
 * @details 所有底/顶点、底/顶边、竖边都按**源实体地址**去重；因此相邻侧面、
 *          侧面与端盖共享同一批拓扑实体，而不是各自复制一份。
 */
struct ExtrusionContext
{
    explicit ExtrusionContext(
        BpxTpStorage& storage,
        const BpxVector3d& sweep)
        : Storage(storage)
        , Sweep(sweep)
    {
    }

    BpxTpStorage& Storage;
    const BpxVector3d& Sweep;

    std::unordered_map<const BpxTpVertex*, BpxHandle<BpxTpVertex>>
        BottomVertices;
    std::unordered_map<const BpxTpVertex*, BpxHandle<BpxTpVertex>>
        TopVertices;

    std::unordered_map<const BpxTpEdge*, BpxHandle<BpxTpEdge>>
        BottomEdges;
    std::unordered_map<const BpxTpEdge*, BpxHandle<BpxTpEdge>>
        TopEdges;
    std::unordered_map<const BpxTpVertex*, BpxHandle<BpxTpEdge>>
        VerticalEdges;

    std::vector<BpxHandle<BpxTpFace>> SideFaces;
};

BpxHandle<BpxTpVertex> GetBottomVertex(
    ExtrusionContext& context,
    const BpxTpVertex& source)
{
    const auto found = context.BottomVertices.find(&source);

    if (found != context.BottomVertices.end())
    {
        return found->second;
    }

    BpxTpVertex& vertex = context.Storage.CreateVertex(source.Point());
    BpxHandle<BpxTpVertex> handle(&vertex);
    context.BottomVertices.emplace(&source, handle);
    return handle;
}

BpxHandle<BpxTpVertex> GetTopVertex(
    ExtrusionContext& context,
    const BpxTpVertex& source)
{
    const auto found = context.TopVertices.find(&source);

    if (found != context.TopVertices.end())
    {
        return found->second;
    }

    BpxTpVertex& vertex = context.Storage.CreateVertex(
        source.Point() + context.Sweep);
    BpxHandle<BpxTpVertex> handle(&vertex);
    context.TopVertices.emplace(&source, handle);
    return handle;
}

BpxHandle<BpxTpEdge> GetBottomEdge(
    ExtrusionContext& context,
    const BpxTpEdge& source)
{
    const auto found = context.BottomEdges.find(&source);

    if (found != context.BottomEdges.end())
    {
        return found->second;
    }

    BpxHandle<BpxCurve3d> curve = source.Curve().Clone();

    if (curve.IsNull())
    {
        throw std::invalid_argument(
            "BpxExtrudeAlgo: failed to clone profile curve");
    }

    BpxTpEdge& edge = context.Storage.CreateEdge(
        std::move(curve),
        GetBottomVertex(context, source.StartVertex()),
        GetBottomVertex(context, source.EndVertex()),
        source.FirstParameter(),
        source.LastParameter(),
        source.Orientation(),
        source.LinearTolerance());

    BpxHandle<BpxTpEdge> handle(&edge);
    context.BottomEdges.emplace(&source, handle);
    return handle;
}

BpxHandle<BpxTpEdge> GetTopEdge(
    ExtrusionContext& context,
    const BpxTpEdge& source)
{
    const auto found = context.TopEdges.find(&source);

    if (found != context.TopEdges.end())
    {
        return found->second;
    }

    BpxHandle<BpxCurve3d> curve =
        BpxMakeHandle<BpxTranslatedCurve3d>(
            source.Curve(), context.Sweep);

    BpxTpEdge& edge = context.Storage.CreateEdge(
        std::move(curve),
        GetTopVertex(context, source.StartVertex()),
        GetTopVertex(context, source.EndVertex()),
        source.FirstParameter(),
        source.LastParameter(),
        source.Orientation(),
        source.LinearTolerance());

    BpxHandle<BpxTpEdge> handle(&edge);
    context.TopEdges.emplace(&source, handle);
    return handle;
}

BpxHandle<BpxTpEdge> GetVerticalEdge(
    ExtrusionContext& context,
    const BpxTpVertex& source)
{
    const auto found = context.VerticalEdges.find(&source);

    if (found != context.VerticalEdges.end())
    {
        return found->second;
    }

    BpxHandle<BpxTpVertex> bottom =
        GetBottomVertex(context, source);
    BpxHandle<BpxTpVertex> top =
        GetTopVertex(context, source);

    BpxHandle<BpxCurve3d> curve = BpxMakeHandle<BpxLine3d>(
        bottom->Point(), context.Sweep);

    BpxTpEdge& edge = context.Storage.CreateEdge(
        std::move(curve),
        std::move(bottom),
        std::move(top),
        0.0,
        1.0,
        BpxOrientation::Forward,
        1e-7);

    BpxHandle<BpxTpEdge> handle(&edge);
    context.VerticalEdges.emplace(&source, handle);
    return handle;
}

/**
 * @brief 为端盖边构造参数域 pcurve
 * @details 只处理能精确表达的解析曲线：
 *          - 直线：投影两端点，方向按**单位边参数**换算，使 pcurve 的 t 与边参数一致；
 *          - 圆：要求圆平面法向与端盖平面法向同向（反向时参数化为顺时针，
 *            BpxCircle2d 目前无法表达），记录圆心、半径与参数 0 的参考角。
 *          其它曲线（Bézier/NURBS 等）暂无对应 pcurve 类型，返回空句柄。
 */
BpxHandle<BpxCurve2d> MakeCapPCurve(
    const BpxTpEdge& edge,
    const BpxPlaneSurface& surface)
{
    const BpxCurve3d& curve = edge.Curve();
    const double first = edge.FirstParameter();
    const double last = edge.LastParameter();

    if (dynamic_cast<const BpxLine3d*>(&curve) != nullptr)
    {
        const double span = last - first;

        if (span <= BpxNsMath::kMinimumLength)
        {
            return {};
        }

        double u0 = 0.0;
        double v0 = 0.0;
        double u1 = 0.0;
        double v1 = 0.0;

        if (!surface.Project(curve.Value(first), u0, v0) ||
            !surface.Project(curve.Value(last), u1, v1))
        {
            return {};
        }

        return BpxMakeHandle<BpxLine2d>(
            BpxPoint2d(u0, v0),
            (u1 - u0) / span,
            (v1 - v0) / span);
    }

    if (const BpxCircle3d* circle = dynamic_cast<const BpxCircle3d*>(&curve))
    {
        const double alignment = BpxNsMath::Dot(
            circle->NormalDirection(), surface.NormalDirection());

        if (std::abs(alignment) <= BpxNsMath::kMinimumLength)
        {
            return {};
        }

        // 圆平面法向与端盖法向相反时，三维参数化投影到 uv 后为顺时针，
        // 用 clockwise 标记保持 pcurve 参数与边参数一致。
        const bool clockwise = alignment < 0.0;

        double cu = 0.0;
        double cv = 0.0;

        if (!surface.Project(circle->Center(), cu, cv))
        {
            return {};
        }

        const BpxPoint3d reference =
            circle->Center() +
            circle->UDirection() * circle->Radius();

        double ru = 0.0;
        double rv = 0.0;

        if (!surface.Project(reference, ru, rv))
        {
            return {};
        }

        const double angle = std::atan2(rv - cv, ru - cu);

        return BpxMakeHandle<BpxCircle2d>(
            BpxPoint2d(cu, cv),
            circle->Radius(),
            angle,
            clockwise);
    }

    return {};
}

BpxHandle<BpxTpFace> CreateSideFace(
    ExtrusionContext& context,
    const BpxTpCoEdge& source,
    BpxOrientation orientation)
{
    const BpxTpEdge& sourceEdge = source.GetEdge();

    BpxHandle<BpxTpEdge> bottom =
        GetBottomEdge(context, sourceEdge);
    BpxHandle<BpxTpEdge> top =
        GetTopEdge(context, sourceEdge);

    BpxHandle<BpxTpEdge> verticalStart =
        GetVerticalEdge(context, source.StartVertex());
    BpxHandle<BpxTpEdge> verticalEnd =
        GetVerticalEdge(context, source.EndVertex());

    BpxTpWire& wire = context.Storage.CreateWire();
    BpxHandle<BpxTpWire> wireHandle(&wire);

    const double first = sourceEdge.FirstParameter();
    const double last = sourceEdge.LastParameter();

    // 侧面参数域：u 沿源边参数，v 沿拉伸方向 [0,1]。
    // pcurve 的参数 t 与边参数一致：u(t)=t，竖边 v(t)=t。
    BpxHandle<BpxCurve2d> bottomPCurve =
        BpxMakeHandle<BpxLine2d>(
            BpxPoint2d(first, 0.0), 1.0, 0.0);
    BpxHandle<BpxCurve2d> topPCurve =
        BpxMakeHandle<BpxLine2d>(
            BpxPoint2d(first, 1.0), 1.0, 0.0);
    BpxHandle<BpxCurve2d> startPCurve =
        BpxMakeHandle<BpxLine2d>(
            BpxPoint2d(first, 0.0), 0.0, 1.0);
    BpxHandle<BpxCurve2d> endPCurve =
        BpxMakeHandle<BpxLine2d>(
            BpxPoint2d(last, 0.0), 0.0, 1.0);

    BpxTpCoEdge& bottomUse = context.Storage.CreateCoEdge(
        bottom, source.Orientation(), std::move(bottomPCurve));
    BpxTpCoEdge& endUp = context.Storage.CreateCoEdge(
        verticalEnd, BpxOrientation::Forward, std::move(endPCurve));
    BpxTpCoEdge& topBack = context.Storage.CreateCoEdge(
        top, Opposite(source.Orientation()), std::move(topPCurve));
    BpxTpCoEdge& startDown = context.Storage.CreateCoEdge(
        verticalStart, BpxOrientation::Reversed, std::move(startPCurve));

    context.Storage.AddCoEdge(wire, bottomUse);
    context.Storage.AddCoEdge(wire, endUp);
    context.Storage.AddCoEdge(wire, topBack);
    context.Storage.AddCoEdge(wire, startDown);

    BpxHandle<BpxSurface3d> surface =
        BpxMakeHandle<BpxLinearSweepSurface>(
            sourceEdge.Curve(),
            context.Sweep,
            sourceEdge.FirstParameter(),
            sourceEdge.LastParameter());

    BpxTpFace& face = context.Storage.CreateFace(
        std::move(surface), wireHandle, orientation);

    return BpxHandle<BpxTpFace>(&face);
}

struct LoopTopology
{
    BpxHandle<BpxTpWire> BottomWire;
    BpxHandle<BpxTpWire> TopWire;
};

LoopTopology BuildLoop(
    ExtrusionContext& context,
    const BpxTpWire& source,
    BpxOrientation sideOrientation,
    const BpxPlaneSurface& bottomSurface,
    const BpxPlaneSurface& topSurface)
{
    BpxTpWire& bottomWire = context.Storage.CreateWire();
    BpxTpWire& topWire = context.Storage.CreateWire();

    LoopTopology result{
        BpxHandle<BpxTpWire>(&bottomWire),
        BpxHandle<BpxTpWire>(&topWire),
    };

    for (std::size_t i = 0; i < source.CoEdgeCount(); ++i)
    {
        const BpxTpCoEdge& sourceCoEdge =
            source.GetCoEdge(i);

        BpxHandle<BpxTpEdge> bottom =
            GetBottomEdge(context, sourceCoEdge.GetEdge());
        BpxHandle<BpxTpEdge> top =
            GetTopEdge(context, sourceCoEdge.GetEdge());

        BpxHandle<BpxCurve2d> bottomPCurve =
            MakeCapPCurve(sourceCoEdge.GetEdge(), bottomSurface);
        BpxHandle<BpxCurve2d> topPCurve =
            MakeCapPCurve(sourceCoEdge.GetEdge(), topSurface);

        BpxTpCoEdge& bottomUse = context.Storage.CreateCoEdge(
            bottom,
            sourceCoEdge.Orientation(),
            std::move(bottomPCurve));
        BpxTpCoEdge& topUse = context.Storage.CreateCoEdge(
            top,
            sourceCoEdge.Orientation(),
            std::move(topPCurve));

        context.Storage.AddCoEdge(bottomWire, bottomUse);
        context.Storage.AddCoEdge(topWire, topUse);

        context.SideFaces.push_back(
            CreateSideFace(context, sourceCoEdge, sideOrientation));
    }

    return result;
}

BpxHandle<BpxPlaneSurface> MakeCapPlane(
    const BpxProfilePlane& plane,
    const BpxVector3d& offset)
{
    return BpxMakeHandle<BpxPlaneSurface>(
        plane.Origin + offset,
        plane.UDirection,
        plane.VDirection);
}

BpxVector3d MakeDisplacement(
    const BpxVector3d& direction,
    double height)
{
    if (!std::isfinite(height) || height <= 0.0)
    {
        throw std::invalid_argument(
            "BpxExtrudeAlgo: height must be finite and positive");
    }

    if (!BpxNsMath::IsFinite(direction) ||
        direction.Length() <= BpxNsMath::kMinimumLength)
    {
        throw std::invalid_argument(
            "BpxExtrudeAlgo: direction must be finite and non-zero");
    }

    return direction.Normalized() * height;
}

BpxHandle<BpxShape> BuildExtrusion(
    const BpxShape& profile,
    const BpxVector3d& displacement)
{
    BpxProfilePlane plane =
        BpxProfilePlaneAlgo::AnalyzePlanar(profile);

    if (std::abs(BpxNsMath::Dot(
            plane.Normal, displacement)) <=
        BpxNsMath::kMinimumLength)
    {
        throw std::invalid_argument(
            "BpxExtrudeAlgo: displacement is parallel to the profile plane");
    }

    BpxProfileLoops loops =
        BpxProfilePlaneAlgo::ExtractLoops(profile);

    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();
    BpxTpStorage& storage = graph->Storage();
    ExtrusionContext context(storage, displacement);

    BpxHandle<BpxPlaneSurface> bottomPlane =
        MakeCapPlane(plane, BpxVector3d());
    BpxHandle<BpxPlaneSurface> topPlane =
        MakeCapPlane(plane, displacement);

    // 先按外环、内环顺序建立底/顶线框与侧面
    std::vector<LoopTopology> loopTopology;
    loopTopology.reserve(1 + loops.Inner.size());

    const double side =
        BpxNsMath::Dot(plane.Normal, displacement);
    const BpxOrientation outerSideOrientation =
        side >= 0.0
            ? BpxOrientation::Forward
            : BpxOrientation::Reversed;
    const BpxOrientation innerSideOrientation =
        Opposite(outerSideOrientation);
    const BpxOrientation bottomOrientation =
        side >= 0.0
            ? BpxOrientation::Reversed
            : BpxOrientation::Forward;
    const BpxOrientation topOrientation =
        Opposite(bottomOrientation);

    loopTopology.push_back(BuildLoop(
        context,
        *loops.Outer,
        outerSideOrientation,
        *bottomPlane,
        *topPlane));

    for (const BpxTpWire* inner : loops.Inner)
    {
        loopTopology.push_back(BuildLoop(
            context,
            *inner,
            innerSideOrientation,
            *bottomPlane,
            *topPlane));
    }

    BpxTpFace& bottomFace = storage.CreateFace(
        bottomPlane,
        loopTopology.front().BottomWire,
        bottomOrientation);
    BpxTpFace& topFace = storage.CreateFace(
        topPlane,
        loopTopology.front().TopWire,
        topOrientation);

    for (std::size_t i = 1; i < loopTopology.size(); ++i)
    {
        storage.AddInnerWire(
            bottomFace, *loopTopology[i].BottomWire);
        storage.AddInnerWire(
            topFace, *loopTopology[i].TopWire);
    }

    BpxTpShell& shell = storage.CreateShell();
    BpxHandle<BpxTpShell> shellHandle(&shell);

    for (const auto& face : context.SideFaces)
    {
        storage.AddFace(shell, *face);
    }

    storage.AddFace(shell, bottomFace);
    storage.AddFace(shell, topFace);

    BpxTpSolid& solid = storage.CreateSolid(shellHandle);

    BpxTpIndex& index = graph->Index();
    index.Rebuild(shell);

    if (!index.IsClosedManifoldShell(shell))
    {
        throw std::invalid_argument(
            "BpxExtrudeAlgo: result is not a closed manifold shell");
    }

    return BpxMakeHandle<BpxShape>(std::move(graph), &solid);
}
}  // namespace

BpxVector3d BpxExtrudeAlgo::Displacement(
    const BpxVector3d& direction,
    double height)
{
    return MakeDisplacement(direction, height);
}

BpxHandle<BpxShape> BpxExtrudeAlgo::Profile(
    const BpxShape& profile,
    const BpxVector3d& displacement)
{
    if (!BpxNsMath::IsFinite(displacement) ||
        displacement.Length() <= BpxNsMath::kMinimumLength)
    {
        throw std::invalid_argument(
            "BpxExtrudeAlgo: displacement must be finite and non-zero");
    }

    return BuildExtrusion(profile, displacement);
}
}  // namespace BpxNsAlgorithms

