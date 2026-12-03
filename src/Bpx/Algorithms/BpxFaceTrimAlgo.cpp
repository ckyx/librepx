/**
 * @file    BpxFaceTrimAlgo.cpp
 * @brief   面裁剪实现：平面面 + 内嵌闭合交线 → 内部片 / 外部片
 * @ingroup Algorithms
 */

#include "BpxFaceTrimAlgo.h"

#include "BpxCircle2d.h"
#include "BpxCircle3d.h"
#include "BpxCylinderSurface.h"
#include "BpxEllipse2d.h"
#include "BpxEllipse3d.h"
#include "BpxLine2d.h"
#include "BpxLine3d.h"
#include "BpxMath.h"
#include "BpxPlaneSurface.h"
#include "BpxTpCompound.h"
#include "BpxTpCoEdge.h"
#include "BpxTpEdge.h"
#include "BpxTpGraph.h"
#include "BpxTpStorage.h"
#include "BpxTpWire.h"

#include <algorithm>
#include <cmath>
#include <utility>
#include <cstddef>
#include "BpxNs.h"

namespace BpxNsAlgorithms
{

namespace
{

constexpr double kTwoPi = 6.28318530717958647692;

/// 平面面的 uv 基
struct PlaneFrame
{
    BpxPoint3d Origin;
    BpxVector3d U;
    BpxVector3d V;
    BpxVector3d Normal;

};

PlaneFrame FrameOf(const BpxPlaneSurface& plane)
{
    return PlaneFrame{ plane.Origin(), plane.UDirection(),
                       plane.VDirection(), plane.NormalDirection() };
}

BpxPoint2d ToUv(const PlaneFrame& frame, const BpxPoint3d& point)
{
    const BpxVector3d offset(point.X() - frame.Origin.X(),
                             point.Y() - frame.Origin.Y(),
                             point.Z() - frame.Origin.Z());
    return BpxPoint2d(
        BpxNsMath::Dot(offset, frame.U),
        BpxNsMath::Dot(offset, frame.V));
}

/// 点是否在（直线段围成的）uv 多边形内
bool InsideLoop(
    const std::vector<BpxPoint2d>& loop,
    const BpxPoint2d& point,
    double linearTolerance)
{
    bool inside = false;

    for (std::size_t i = 0, j = loop.size() - 1; i < loop.size(); j = i++)
    {
        const BpxPoint2d& a = loop[i];
        const BpxPoint2d& b = loop[j];


        const bool straddles = (a.V() > point.V()) != (b.V() > point.V());
        if (straddles)
        {
            const double x = a.U()
                + (point.V() - a.V()) * (b.U() - a.U()) / (b.V() - a.V());
            if (point.U() < x)
            {
                inside = !inside;
            }
        }
    }

    return inside;
}

/// 外层线框的 uv 折线（共享边按端点取，边几何按直线处理）
bool OuterPolygon(
    const BpxTpWire& wire,
    const PlaneFrame& frame,
    std::vector<BpxPoint2d>& loop)
{
    loop.clear();

    for (std::size_t i = 0; i < wire.CoEdgeCount(); ++i)
    {
        const BpxTpEdge& edge = wire.GetCoEdge(i).GetEdge();
        const double first = edge.FirstParameter();
        const double last = edge.LastParameter();

        const BpxPoint3d start = edge.Curve().Value(
            edge.Orientation() == BpxOrientation::Forward ? first : last);
        const BpxPoint3d end = edge.Curve().Value(
            edge.Orientation() == BpxOrientation::Forward ? last : first);

        loop.push_back(ToUv(frame, start));
        loop.push_back(ToUv(frame, end));
    }

    return loop.size() >= 6;
}

BpxHandle<BpxCurve2d> CircleAsPcurve(
    const BpxCircle3d& circle,
    const PlaneFrame& frame)
{
    const bool clockwise = BpxNsMath::Dot(circle.NormalDirection(), frame.Normal) < 0.0;

    const BpxPoint2d center = ToUv(frame, circle.Center());
    const double reference = std::atan2(
        BpxNsMath::Dot(circle.UDirection(), frame.V),
        BpxNsMath::Dot(circle.UDirection(), frame.U));

    return BpxMakeHandle<BpxCircle2d>(
        center, circle.Radius(), reference, clockwise);
}

BpxHandle<BpxCurve2d> EllipseAsPcurve(
    const BpxEllipse3d& ellipse,
    const PlaneFrame& frame)
{
    if (BpxNsMath::Dot(ellipse.NormalDirection(), frame.Normal) < 0.0)
    {
        return BpxHandle<BpxCurve2d>();
    }

    const double alongU = BpxNsMath::Dot(ellipse.MajorDirection(), frame.U);
    const double alongV = BpxNsMath::Dot(ellipse.MajorDirection(), frame.V);

    const double majorRadius = ellipse.MajorRadius();
    const double minorRadius = ellipse.MinorRadius();

    if (std::fabs(std::fabs(alongU) - 1.0) <= 1e-9)
    {
        return BpxMakeHandle<BpxEllipse2d>(
            ToUv(frame, ellipse.Center()), majorRadius, minorRadius, 0.0, alongU < 0.0);
    }

    if (std::fabs(std::fabs(alongV) - 1.0) <= 1e-9)
    {
        return BpxMakeHandle<BpxEllipse2d>(
            ToUv(frame, ellipse.Center()), minorRadius, majorRadius, 0.0, false);
    }

    // 长轴与 uv 基不正交/不平行：uv 图不是轴对齐椭圆，无法解析表达
    return BpxHandle<BpxCurve2d>();
}

/// 复制一条线框：几何曲线克隆、参数原样、方向原样
BpxTpWire& CloneWire(
    BpxTpStorage& storage,
    const BpxTpWire& source)
{
    BpxTpWire& wire = storage.CreateWire(source.Orientation());

    std::vector<BpxTpVertex*> pool;
    std::vector<BpxPoint3d> poolPoints;
    const double tolerance = storage.Tolerance().linear;

    auto vertexAt = [&](const BpxPoint3d& point) -> BpxTpVertex&
    {
        for (std::size_t i = 0; i < poolPoints.size(); ++i)
        {
            if (poolPoints[i].Distance2(point) <= tolerance * tolerance)
            {
                return *pool[i];
            }
        }
        poolPoints.push_back(point);
        pool.push_back(&storage.CreateVertex(point));
        return *pool.back();
    };

    for (std::size_t i = 0; i < source.CoEdgeCount(); ++i)
    {
        const BpxTpCoEdge& coEdge = source.GetCoEdge(i);
        const BpxTpEdge& edge = coEdge.GetEdge();

        BpxTpVertex& startVertex = vertexAt(edge.Curve().Value(edge.FirstParameter()));
        BpxTpVertex& endVertex = vertexAt(edge.Curve().Value(edge.LastParameter()));

        BpxTpEdge& newEdge = storage.CreateEdge(
            edge.Curve().Clone(), startVertex, endVertex,
            edge.FirstParameter(), edge.LastParameter(),
            BpxOrientation::Forward, tolerance);

        if (coEdge.HasPCurve())
        {
            BpxTpCoEdge& newCoEdge = storage.CreateCoEdge(
                newEdge, coEdge.Orientation(), coEdge.PCurve()->Clone());
            wire.AddCoEdge(newCoEdge);
        }
        else
        {
            BpxTpCoEdge& newCoEdge = storage.CreateCoEdge(
                newEdge, coEdge.Orientation());
            wire.AddCoEdge(newCoEdge);
        }
    }

    return wire;
}
/// uv 平面内的圆锥曲线（圆按等轴椭圆处理）
struct Conic2d
{
    double CenterU = 0.0;
    double CenterV = 0.0;
    double A = 0.0;
    double B = 0.0;
    double ReferenceAngle = 0.0;
    bool Clockwise = false;
};

BpxPoint3d To3d(const PlaneFrame& frame, const BpxPoint2d& point)
{
    return frame.Origin + frame.U * point.U() + frame.V * point.V();
}

bool ConicOf(const BpxCurve2d& curve, Conic2d& conic)
{
    if (const BpxCircle2d* circle = dynamic_cast<const BpxCircle2d*>(&curve))
    {
        conic.CenterU = circle->Center().U();
        conic.CenterV = circle->Center().V();
        conic.A = circle->Radius();
        conic.B = circle->Radius();
        conic.ReferenceAngle = circle->ReferenceAngle();
        conic.Clockwise = circle->IsClockwise();
        return true;
    }

    if (const BpxEllipse2d* ellipse = dynamic_cast<const BpxEllipse2d*>(&curve))
    {
        conic.CenterU = ellipse->Center().U();
        conic.CenterV = ellipse->Center().V();
        conic.A = ellipse->MajorRadius();
        conic.B = ellipse->MinorRadius();
        conic.ReferenceAngle = ellipse->ReferenceAngle();
        conic.Clockwise = ellipse->IsClockwise();
        return true;
    }

    return false;
}

BpxPoint2d ToLocal(const Conic2d& conic, const BpxPoint2d& point)
{
    const double du = point.U() - conic.CenterU;
    const double dv = point.V() - conic.CenterV;

    const double cosRef = std::cos(conic.ReferenceAngle);
    const double sinRef = std::sin(conic.ReferenceAngle);

    return BpxPoint2d(
        du * cosRef + dv * sinRef,
        -du * sinRef + dv * cosRef);
}

bool InsideConic(const Conic2d& conic, const BpxPoint2d& point)
{
    const BpxPoint2d local = ToLocal(conic, point);
    const double x = local.U() / conic.A;
    const double y = local.V() / conic.B;

    return x * x + y * y <= 1.0 + 1e-12;
}

double NormalizeParameter(double parameter)
{
    double t = std::fmod(parameter, kTwoPi);
    if (t < 0.0)
    {
        t += kTwoPi;
    }
    return t;
}

bool ParameterOf(const Conic2d& conic, const BpxPoint2d& point, double& parameter)
{
    const BpxPoint2d local = ToLocal(conic, point);

    const double theta = std::atan2(local.V() / conic.B, local.U() / conic.A);

    parameter = conic.Clockwise
        ? NormalizeParameter(conic.ReferenceAngle - theta)
        : NormalizeParameter(theta - conic.ReferenceAngle);

    return true;
}

/// 交线与边界折线的交点
struct UvCrossing
{
    double Parameter = 0.0;
    std::size_t Segment = 0;
    double SegmentParameter = 0.0;
    BpxPoint2d Point;
};

void CollectCrossings(
    const Conic2d& conic,
    const std::vector<BpxPoint2d>& outline,
    double epsilon,
    std::vector<UvCrossing>& crossings)
{
    crossings.clear();

    const std::size_t count = outline.size();

    for (std::size_t i = 0; i < count; ++i)
    {
        const BpxPoint2d& p0 = outline[i];
        const BpxPoint2d& p1 = outline[(i + 1) % count];

        const double du = p1.U() - p0.U();
        const double dv = p1.V() - p0.V();
        const double lengthSquared = du * du + dv * dv;
        if (lengthSquared <= epsilon * epsilon)
        {
            continue;
        }

        const BpxPoint2d local0 = ToLocal(conic, p0);
        const BpxPoint2d local1 = ToLocal(conic, p1);

        const double dx = local1.U() - local0.U();
        const double dy = local1.V() - local0.V();

        // dy·x - dx·y = dy·x0 - dx·y0，其中 x = a cosθ、y = b sinθ
        const double a = conic.A * dy;
        const double b = -conic.B * dx;
        const double k = dy * local0.U() - dx * local0.V();

        const double amplitude = std::hypot(a, b);
        if (amplitude <= 1e-12)
        {
            continue;
        }

        double ratio = k / amplitude;
        if (ratio < -1.0 - 1e-12 || ratio > 1.0 + 1e-12)
        {
            continue;
        }
        ratio = std::fmax(-1.0, std::fmin(1.0, ratio));

        const double phase = std::atan2(b, a);
        const double delta = std::acos(ratio);

        for (int sign = -1; sign <= 1; sign += 2)
        {
            const double theta = NormalizeParameter(phase + sign * delta);

            const double cosRef = std::cos(conic.ReferenceAngle);
            const double sinRef = std::sin(conic.ReferenceAngle);

            const double x = conic.A * std::cos(theta);
            const double y = conic.B * std::sin(theta);

            const BpxPoint2d point(
                conic.CenterU + x * cosRef - y * sinRef,
                conic.CenterV + x * sinRef + y * cosRef);

            const double along =
                ((point.U() - p0.U()) * du + (point.V() - p0.V()) * dv) / lengthSquared;

            const double slack = epsilon / std::sqrt(lengthSquared);
            if (along < -slack || along > 1.0 + slack)
            {
                continue;
            }

            double parameter = 0.0;
            if (!ParameterOf(conic, point, parameter))
            {
                continue;
            }

            crossings.push_back(UvCrossing{parameter, i, along, point});
        }
    }

    std::sort(crossings.begin(), crossings.end(),
              [](const UvCrossing& lhs, const UvCrossing& rhs)
              { return lhs.Parameter < rhs.Parameter; });

    // 相邻重复（顶点点、切点）合并
    std::vector<UvCrossing> unique;
    for (const UvCrossing& crossing : crossings)
    {
        if (!unique.empty())
        {
            const UvCrossing& last = unique.back();
            const double gap = std::fabs(crossing.Parameter - last.Parameter);
            const double distance = std::hypot(
                crossing.Point.U() - last.Point.U(),
                crossing.Point.V() - last.Point.V());

            if (gap <= 1e-7 || distance <= epsilon * 10.0)
            {
                continue;
            }
        }

        unique.push_back(crossing);
    }

    // 参数跨 0 / 2π 的重复
    while (unique.size() >= 2)
    {
        const UvCrossing& front = unique.front();
        const UvCrossing& back = unique.back();
        const double gap = kTwoPi - back.Parameter + front.Parameter;
        const double distance = std::hypot(
            front.Point.U() - back.Point.U(),
            front.Point.V() - back.Point.V());

        if (gap <= 1e-7 || distance <= epsilon * 10.0)
        {
            unique.pop_back();
        }
        else
        {
            break;
        }
    }

    crossings.swap(unique);
}

/// 顶点按位置池化，保证接缝处同一个顶点
struct VertexPool
{
    BpxTpStorage& Storage;
    std::vector<BpxTpVertex*> Vertices;
    std::vector<BpxPoint3d> Points;
    double Tolerance = 0.0;

    BpxTpVertex& At(const BpxPoint3d& point)
    {
        for (std::size_t i = 0; i < Points.size(); ++i)
        {
            if (Points[i].Distance2(point) <= Tolerance * Tolerance)
            {
                return *Vertices[i];
            }
        }

        Points.push_back(point);
        Vertices.push_back(&Storage.CreateVertex(point));
        return *Vertices.back();
    }
};

/// 一条直线边及其 uv 直线 pcurve
struct PcurveEdge
{
    BpxTpEdge* Edge = nullptr;
    BpxHandle<BpxCurve2d> PCurve;
};

std::vector<PcurveEdge> AddChain(
    BpxTpStorage& storage,
    VertexPool& pool,
    const PlaneFrame& frame,
    const std::vector<BpxPoint2d>& points,
    double tolerance)
{
    std::vector<PcurveEdge> edges;

    for (std::size_t i = 1; i < points.size(); ++i)
    {
        const BpxPoint2d& a = points[i - 1];
        const BpxPoint2d& b = points[i];

        const double du = b.U() - a.U();
        const double dv = b.V() - a.V();
        const double length = std::hypot(du, dv);

        if (length <= tolerance)
        {
            continue;
        }

        const BpxPoint3d startPoint = To3d(frame, a);
        const BpxPoint3d endPoint = To3d(frame, b);

        const BpxVector3d direction(
            (endPoint.X() - startPoint.X()) / length,
            (endPoint.Y() - startPoint.Y()) / length,
            (endPoint.Z() - startPoint.Z()) / length);

        BpxTpVertex& start = pool.At(startPoint);
        BpxTpVertex& end = pool.At(endPoint);

        BpxTpEdge& edge = storage.CreateEdge(
            BpxMakeHandle<BpxLine3d>(startPoint, direction),
            start, end, 0.0, length, BpxOrientation::Forward, tolerance);

        edges.push_back(PcurveEdge{
            &edge,
            BpxMakeHandle<BpxLine2d>(a, du / length, dv / length)});
    }

    return edges;
}

void AddChainCoEdges(
    BpxTpStorage& storage,
    BpxTpWire& wire,
    const std::vector<PcurveEdge>& chain,
    bool reversed)
{
    if (reversed)
    {
        for (auto it = chain.rbegin(); it != chain.rend(); ++it)
        {
            wire.AddCoEdge(storage.CreateCoEdge(
                *it->Edge, BpxOrientation::Reversed, it->PCurve->Clone()));
        }
    }
    else
    {
        for (const PcurveEdge& item : chain)
        {
            wire.AddCoEdge(storage.CreateCoEdge(
                *item.Edge, BpxOrientation::Forward, item.PCurve->Clone()));
        }
    }
}

std::vector<BpxPoint2d> ChainPoints(
    const std::vector<BpxPoint2d>& outline,
    const UvCrossing& from,
    const UvCrossing& to)
{
    std::vector<BpxPoint2d> points;
    points.push_back(from.Point);

    const std::size_t count = outline.size();

    if (from.Segment == to.Segment && to.SegmentParameter > from.SegmentParameter)
    {
        points.push_back(to.Point);
        return points;
    }

    std::size_t segment = (from.Segment + 1) % count;
    while (segment != to.Segment)
    {
        points.push_back(outline[segment]);
        segment = (segment + 1) % count;
    }

    points.push_back(outline[to.Segment]);
    points.push_back(to.Point);
    return points;
}

BpxPoint2d ChainSample(const std::vector<BpxPoint2d>& chain)
{
    if (chain.size() >= 3)
    {
        return chain[chain.size() / 2];
    }

    return BpxPoint2d(
        (chain.front().U() + chain.back().U()) * 0.5,
        (chain.front().V() + chain.back().V()) * 0.5);
}

/// 交线整条落在面内：切成内部片 + 外部片
BpxResult<BpxShape> SplitEmbedded(
    const BpxTpFace& face,
    const BpxCurve3d& curve,
    const BpxHandle<BpxCurve2d>& pcurve,
    double eps)
{
    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();
    BpxTpStorage& storage = graph->Storage();
    BpxHandle<BpxSurface3d> surface = face.Surface().Clone();

    // 交线自身的边：闭合曲线从 0 到 2π，起止同一个缝顶点
    BpxTpVertex& seam = storage.CreateVertex(curve.Value(0.0));
    BpxTpEdge& trimEdge = storage.CreateEdge(
        curve.Clone(), seam, seam, 0.0, kTwoPi, BpxOrientation::Forward, eps);

    // 内部片：外环 = 交线
    BpxTpWire& innerWire = storage.CreateWire();
    innerWire.AddCoEdge(storage.CreateCoEdge(
        trimEdge, BpxOrientation::Forward, pcurve->Clone()));

    BpxTpFace& innerFace = storage.CreateFace(
        surface, innerWire, BpxOrientation::Forward);

    // 外部片：原边界 + 交线作为内环（反向）
    BpxTpWire& outerWire = CloneWire(storage, face.OuterWire());

    BpxTpFace& outerFace = storage.CreateFace(
        surface, outerWire, face.Orientation());

    for (std::size_t i = 0; i < face.InnerWireCount(); ++i)
    {
        BpxTpWire& hole = CloneWire(storage, face.GetInnerWire(i));
        outerFace.AddInnerWire(hole);
    }

    BpxTpWire& trimHole = storage.CreateWire();
    trimHole.AddCoEdge(storage.CreateCoEdge(
        trimEdge, BpxOrientation::Reversed, pcurve->Clone()));
    outerFace.AddInnerWire(trimHole);

    BpxTpCompound& compound = storage.CreateCompound();
    compound.AddShape(innerFace);
    compound.AddShape(outerFace);

    return BpxOk(BpxShape(std::move(graph), &compound));
}

/// 交线跨出边界一次：边界折线 + 两段圆弧围成内部片 / 外部片
BpxResult<BpxShape> SplitCrossing(
    const BpxTpFace& face,
    const PlaneFrame& frame,
    const BpxCurve3d& curve,
    const BpxHandle<BpxCurve2d>& pcurve,
    const Conic2d& conic,
    const std::vector<BpxPoint2d>& outline,
    const std::vector<UvCrossing>& crossings,
    double eps)
{
    if (crossings.size() != 2)
    {
        return BpxFail<BpxShape>(BpxStatus::Unsupported);
    }

    const UvCrossing& first = crossings[0];
    const UvCrossing& second = crossings[1];

    const double t0 = first.Parameter;
    const double t1 = second.Parameter;

    const std::vector<BpxPoint2d> forward = ChainPoints(outline, first, second);
    const std::vector<BpxPoint2d> backward = ChainPoints(outline, second, first);

    if (forward.size() < 2 || backward.size() < 2)
    {
        return BpxFail<BpxShape>(BpxStatus::InvalidTopology);
    }

    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();
    BpxTpStorage& storage = graph->Storage();
    BpxHandle<BpxSurface3d> surface = face.Surface().Clone();

    VertexPool pool{ storage };
    pool.Tolerance = storage.Tolerance().linear;

    const std::vector<PcurveEdge> forwardEdges =
        AddChain(storage, pool, frame, forward, eps);
    const std::vector<PcurveEdge> backwardEdges =
        AddChain(storage, pool, frame, backward, eps);

    if (forwardEdges.empty() || backwardEdges.empty())
    {
        return BpxFail<BpxShape>(BpxStatus::InvalidTopology);
    }

    const bool forwardInsideCurve = InsideConic(conic, ChainSample(forward));

    const BpxPoint2d midSample = ToUv(frame, curve.Value((t0 + t1) * 0.5));
    const bool innerArcInsideFace = InsideLoop(outline, midSample, eps);

    BpxTpVertex& startVertex = pool.At(curve.Value(t0));
    BpxTpVertex& endVertex = pool.At(curve.Value(t1));

    BpxTpEdge& innerArc = storage.CreateEdge(
        curve.Clone(), startVertex, endVertex, t0, t1,
        BpxOrientation::Forward, eps);

    BpxTpEdge& outerArc = storage.CreateEdge(
        curve.Clone(), endVertex, startVertex, t1, t0 + kTwoPi,
        BpxOrientation::Forward, eps);

    auto addChain = [&](BpxTpWire& wire, bool chainIsForward, bool fromFirstToSecond)
    {
        const bool reverse = (chainIsForward != fromFirstToSecond);
        AddChainCoEdges(
            storage, wire,
            chainIsForward ? forwardEdges : backwardEdges,
            reverse);
    };

    const bool useInnerArc = innerArcInsideFace;
    BpxTpEdge& faceArc = useInnerArc ? innerArc : outerArc;

    // 曲线 ∩ 面：面内那段圆弧 + 落在曲线内的边界
    BpxTpWire& innerWire = storage.CreateWire();
    innerWire.AddCoEdge(storage.CreateCoEdge(
        faceArc, BpxOrientation::Forward, pcurve->Clone()));
    addChain(innerWire, forwardInsideCurve, !useInnerArc);

    BpxTpFace& innerFace = storage.CreateFace(
        surface, innerWire, BpxOrientation::Forward);

    // 面 \ 曲线：同一段圆弧反向 + 落在曲线外的边界
    BpxTpWire& outerWire = storage.CreateWire();
    outerWire.AddCoEdge(storage.CreateCoEdge(
        faceArc, BpxOrientation::Reversed, pcurve->Clone()));
    addChain(outerWire, !forwardInsideCurve, useInnerArc);

    BpxTpFace& outerFace = storage.CreateFace(
        surface, outerWire, face.Orientation());

    for (std::size_t i = 0; i < face.InnerWireCount(); ++i)
    {
        BpxTpWire& hole = CloneWire(storage, face.GetInnerWire(i));
        outerFace.AddInnerWire(hole);
    }
    BpxTpCompound& compound = storage.CreateCompound();
    compound.AddShape(innerFace);
    compound.AddShape(outerFace);

    return BpxOk(BpxShape(std::move(graph), &compound));
}

}  // namespace

BpxResult<BpxShape> BpxFaceTrimAlgo::SplitByClosedCurve(
    const BpxTpFace& face,
    const BpxCurve3d& curve,
    double linearTolerance)
{
    const double eps = linearTolerance > 0.0 ? linearTolerance : 1e-9;

    const BpxPlaneSurface* plane = dynamic_cast<const BpxPlaneSurface*>(&face.Surface());
    if (plane == nullptr)
    {
        return BpxFail<BpxShape>(BpxStatus::Unsupported);
    }

    const PlaneFrame frame = FrameOf(*plane);

    // uv 必须是单位正交基，否则 (u, v) 不是等距坐标，圆弧映射无法解析表达
    const double uu = BpxNsMath::Dot(frame.U, frame.U);
    const double uv = BpxNsMath::Dot(frame.U, frame.V);
    const double vv = BpxNsMath::Dot(frame.V, frame.V);

    if (std::fabs(uu - 1.0) > 1e-9 || std::fabs(vv - 1.0) > 1e-9
        || std::fabs(uv) > 1e-9)
    {
        return BpxFail<BpxShape>(BpxStatus::Unsupported);
    }

    // 交线的 uv 参数化
    BpxHandle<BpxCurve2d> pcurve;

    if (const BpxCircle3d* circle = dynamic_cast<const BpxCircle3d*>(&curve))
    {
        pcurve = CircleAsPcurve(*circle, frame);
    }
    else if (const BpxEllipse3d* ellipse = dynamic_cast<const BpxEllipse3d*>(&curve))
    {
        pcurve = EllipseAsPcurve(*ellipse, frame);
    }

    if (pcurve == nullptr)
    {
        return BpxFail<BpxShape>(BpxStatus::Unsupported);
    }

    std::vector<BpxPoint2d> outline;
    if (!OuterPolygon(face.OuterWire(), frame, outline))
    {
        return BpxFail<BpxShape>(BpxStatus::InvalidTopology);
    }

    Conic2d conic;
    if (!ConicOf(*pcurve, conic))
    {
        return BpxFail<BpxShape>(BpxStatus::Unsupported);
    }

    std::vector<UvCrossing> crossings;
    CollectCrossings(conic, outline, eps, crossings);

    if (crossings.empty())
    {
        // 与边界无交点：整条交线要么在面内，要么整个在面外
        for (int i = 0; i < 16; ++i)
        {
            const double parameter = i * kTwoPi / 16.0;
            const BpxPoint2d sample = ToUv(frame, curve.Value(parameter));

            if (!InsideLoop(outline, sample, eps))
            {
                return BpxFail<BpxShape>(BpxStatus::Unsupported);
            }
        }

        return SplitEmbedded(face, curve, pcurve, eps);
    }

    // 目前只处理「跨边界两次」（一进一出）；更多交点是多环 arrangement，尚未接入
    if (crossings.size() != 2)
    {
        return BpxFail<BpxShape>(BpxStatus::Unsupported);
    }

    return SplitCrossing(face, frame, curve, pcurve, conic, outline, crossings, eps);
}

namespace
{
/// 圆柱面片的参数块：外环 = 两条母线（u = uLeft / uRight）+ 上下两条圆弧
struct CylinderPatch
{
    BpxPoint3d Origin;
    BpxVector3d Axis;
    BpxVector3d U;
    BpxVector3d V;
    double Radius = 0.0;
    double ULeft = 0.0;
    double URight = 0.0;
    double VMin = 0.0;
    double VMax = 0.0;
    bool Closed = false;   ///< true 表示外环是整圈上下两条圆（闭合圆柱侧面）
};

double WrapToRange(double angle, double reference)
{
    const double kTwoPi = 6.283185307179586476925286766559005768;

    double value = angle - reference;
    while (value < 0.0)
    {
        value += kTwoPi;
    }
    while (value >= kTwoPi)
    {
        value -= kTwoPi;
    }

    return reference + value;
}

/// 识别外环：两个圆（上下圆弧）与两条轴向直线（母线），并解出参数块
bool DescribeCylinderPatch(
    const BpxTpFace& face,
    const BpxCylinderSurface& cylinder,
    double linearTolerance,
    CylinderPatch& patch)
{
    patch.Origin = cylinder.Origin();
    patch.Axis = cylinder.AxisDirection();
    patch.U = cylinder.UDirection();
    patch.V = cylinder.VDirection();
    patch.Radius = cylinder.Radius();

    auto isCircle = [](const BpxTpEdge& edge)
    {
        return dynamic_cast<const BpxCircle3d*>(&edge.Curve()) != nullptr;
    };

    auto axialOf = [&](const BpxPoint3d& point)
    {
        const BpxVector3d offset(point.X() - patch.Origin.X(),
                                 point.Y() - patch.Origin.Y(),
                                 point.Z() - patch.Origin.Z());
        return BpxNsMath::Dot(offset, patch.Axis);
    };

    const BpxTpWire& wire = face.OuterWire();

    // 整圈闭合侧面：外环一条闭合圆 + 一条内环闭合圆（上、下边界）
    if (wire.CoEdgeCount() == 1)
    {
        if (!isCircle(wire.GetCoEdge(0).GetEdge()))
        {
            return false;
        }

        if (face.InnerWireCount() != 1)
        {
            return false;
        }

        const BpxTpWire& inner = face.GetInnerWire(0);
        if (inner.CoEdgeCount() != 1 || !isCircle(inner.GetCoEdge(0).GetEdge()))
        {
            return false;
        }

        const BpxCircle3d& bottom = static_cast<const BpxCircle3d&>(
            wire.GetCoEdge(0).GetEdge().Curve());
        const BpxCircle3d& top = static_cast<const BpxCircle3d&>(
            inner.GetCoEdge(0).GetEdge().Curve());

        const double bottomV = axialOf(bottom.Center());
        const double topV = axialOf(top.Center());

        patch.VMin = bottomV < topV ? bottomV : topV;
        patch.VMax = bottomV < topV ? topV : bottomV;
        patch.ULeft = 0.0;
        patch.URight = 6.283185307179586476925286766559005768;
        patch.Closed = true;

        return patch.VMax - patch.VMin > linearTolerance;
    }

    if (wire.CoEdgeCount() != 4)
    {
        return false;
    }

    int lineCount = 0;
    int arcCount = 0;
    double leftAngle = 0.0;
    double rightAngle = 0.0;
    double vMin = 0.0;
    double vMax = 0.0;
    bool hasV = false;

    for (std::size_t i = 0; i < wire.CoEdgeCount(); ++i)
    {
        const BpxTpCoEdge& coEdge = wire.GetCoEdge(i);
        const BpxTpEdge& edge = coEdge.GetEdge();

        const double startV = axialOf(coEdge.StartVertex().Point());
        const double endV = axialOf(coEdge.EndVertex().Point());

        if (!hasV)
        {
            vMin = startV < endV ? startV : endV;
            vMax = startV < endV ? endV : startV;
            hasV = true;
        }
        else
        {
            vMin = std::fmin(vMin, std::fmin(startV, endV));
            vMax = std::fmax(vMax, std::fmax(startV, endV));
        }

        if (dynamic_cast<const BpxLine3d*>(&edge.Curve()) != nullptr)
        {
            ++lineCount;

            const BpxVector3d offset(
                coEdge.StartVertex().Point().X() - patch.Origin.X(),
                coEdge.StartVertex().Point().Y() - patch.Origin.Y(),
                coEdge.StartVertex().Point().Z() - patch.Origin.Z());

            const double u = std::atan2(
                BpxNsMath::Dot(offset, patch.V),
                BpxNsMath::Dot(offset, patch.U));

            if (lineCount == 1)
            {
                leftAngle = u;
            }
            else
            {
                rightAngle = u;
            }
        }
        else if (isCircle(edge))
        {
            ++arcCount;
        }
        else
        {
            return false;
        }
    }

    if (lineCount != 2 || arcCount != 2)
    {
        return false;
    }

    double low = WrapToRange(leftAngle, 0.0);
    double high = WrapToRange(rightAngle, 0.0);

    if (high <= low)
    {
        high += 6.283185307179586476925286766559005768;
    }

    // 面片在圆周方向不超过一整圈：跨度若大于半圈，说明左右登记反了
    const double kPi = 3.14159265358979323846;
    if (high - low > kPi)
    {
        const double swappedLow = high - 6.283185307179586476925286766559005768;
        const double swappedHigh = low;
        low = swappedLow;
        high = swappedHigh;
    }

    if (!(high - low > linearTolerance))
    {
        return false;
    }

    patch.ULeft = low;
    patch.URight = high;
    patch.VMin = vMin;
    patch.VMax = vMax;
    return patch.VMax - patch.VMin > linearTolerance;
}
}  // namespace

BpxResult<BpxShape> BpxFaceTrimAlgo::SplitCylinderByGeneratrices(
    const BpxTpFace& face,
    const std::vector<double>& angles,
    double linearTolerance)
{
    const double eps = linearTolerance > 0.0 ? linearTolerance : 1e-9;

    const BpxCylinderSurface* cylinder =
        dynamic_cast<const BpxCylinderSurface*>(&face.Surface());
    if (cylinder == nullptr)
    {
        return BpxFail<BpxShape>(BpxStatus::Unsupported);
    }

    CylinderPatch patch{BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(0.0, 0.0, 1.0),
                        BpxVector3d(1.0, 0.0, 0.0), BpxVector3d(0.0, 1.0, 0.0),
                        0.0, 0.0, 0.0, 0.0, 0.0};
    if (!DescribeCylinderPatch(face, *cylinder, eps, patch))
    {
        return BpxFail<BpxShape>(BpxStatus::Unsupported);
    }

    // 刀线角度归一化，排序去重
    std::vector<double> cuts;
    cuts.reserve(angles.size());

    const double kTwoPi = 6.283185307179586476925286766559005768;
    for (double angle : angles)
    {
        double value = angle;

        if (patch.Closed)
        {
            value = std::fmod(value, kTwoPi);
            if (value < 0.0)
            {
                value += kTwoPi;
            }
            if (value <= eps || value >= kTwoPi - eps)
            {
                return BpxFail<BpxShape>(BpxStatus::Unsupported);
            }
        }
        else
        {
            while (value <= patch.ULeft)
            {
                value += kTwoPi;
            }
            while (value >= patch.URight)
            {
                value -= kTwoPi;
            }

            if (!(value > patch.ULeft + eps) || !(value < patch.URight - eps))
            {
                return BpxFail<BpxShape>(BpxStatus::Unsupported);
            }
        }

        cuts.push_back(value);
    }

    std::sort(cuts.begin(), cuts.end());

    for (std::size_t i = 1; i < cuts.size(); ++i)
    {
        if (cuts[i] - cuts[i - 1] <= eps)
        {
            return BpxFail<BpxShape>(BpxStatus::Unsupported);
        }
    }

    if (patch.Closed && cuts.size() < 2)
    {
        return BpxFail<BpxShape>(BpxStatus::Unsupported);
    }

    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();
    BpxTpStorage& storage = graph->Storage();
    BpxHandle<BpxSurface3d> surface = face.Surface().Clone();

    // 顶点池：同一参数位置共用同一个 BpxTpVertex，线框才会判闭合
    std::vector<BpxPoint3d> pooledPoints;
    std::vector<BpxTpVertex*> pooledVertices;
    const double tolerance = storage.Tolerance().linear;

    auto vertexAt = [&](const BpxPoint3d& point) -> BpxTpVertex&
    {
        for (std::size_t i = 0; i < pooledPoints.size(); ++i)
        {
            if (pooledPoints[i].Distance2(point) <= tolerance * tolerance)
            {
                return *pooledVertices[i];
            }
        }
        pooledPoints.push_back(point);
        pooledVertices.push_back(&storage.CreateVertex(point));
        return *pooledVertices.back();
    };

    const double height = patch.VMax - patch.VMin;

    // 每一小段的左右角度
    std::vector<std::pair<double, double>> spans;

    if (patch.Closed)
    {
        for (std::size_t i = 0; i < cuts.size(); ++i)
        {
            const double left = cuts[i];
            const double right = (i + 1 < cuts.size()) ? cuts[i + 1] : cuts[0] + kTwoPi;
            spans.emplace_back(left, right);
        }
    }
    else
    {
        std::vector<double> edges = {patch.ULeft};
        edges.insert(edges.end(), cuts.begin(), cuts.end());
        edges.push_back(patch.URight);

        for (std::size_t i = 0; i + 1 < edges.size(); ++i)
        {
            spans.emplace_back(edges[i], edges[i + 1]);
        }
    }

    BpxTpCompound& compound = storage.CreateCompound();

    for (const std::pair<double, double>& span : spans)
    {
        const double left = span.first;
        const double right = span.second;

        // 上下圆弧：与曲面同一参数化，圆心在轴上
        auto arcAt = [&](double v, double from, double to) -> BpxTpEdge&
        {
            const BpxPoint3d center(
                patch.Origin.X() + patch.Axis.X() * v,
                patch.Origin.Y() + patch.Axis.Y() * v,
                patch.Origin.Z() + patch.Axis.Z() * v);

            BpxHandle<BpxCircle3d> circle = BpxMakeHandle<BpxCircle3d>(
                center, patch.Axis, patch.U, patch.Radius);

            BpxTpVertex& startVertex = vertexAt(circle->Value(from));
            BpxTpVertex& endVertex = vertexAt(circle->Value(to));

            return storage.CreateEdge(
                circle, startVertex, endVertex, from, to,
                BpxOrientation::Forward, eps);
        };

        // 母线：沿轴向的直线段
        auto lineAt = [&](double u) -> BpxTpEdge&
        {
            const BpxPoint3d lower(
                patch.Origin.X()
                    + patch.U.X() * patch.Radius * std::cos(u)
                    + patch.V.X() * patch.Radius * std::sin(u)
                    + patch.Axis.X() * patch.VMin,
                patch.Origin.Y()
                    + patch.U.Y() * patch.Radius * std::cos(u)
                    + patch.V.Y() * patch.Radius * std::sin(u)
                    + patch.Axis.Y() * patch.VMin,
                patch.Origin.Z()
                    + patch.U.Z() * patch.Radius * std::cos(u)
                    + patch.V.Z() * patch.Radius * std::sin(u)
                    + patch.Axis.Z() * patch.VMin);

            BpxHandle<BpxLine3d> line = BpxMakeHandle<BpxLine3d>(
                lower, patch.Axis);

            BpxTpVertex& startVertex = vertexAt(lower);
            BpxTpVertex& endVertex = vertexAt(lower + patch.Axis * height);

            return storage.CreateEdge(
                line, startVertex, endVertex, 0.0, height,
                BpxOrientation::Forward, eps);
        };

        BpxTpEdge& bottom = arcAt(patch.VMin, left, right);
        BpxTpEdge& rightEdge = lineAt(right);
        BpxTpEdge& top = arcAt(patch.VMax, left, right);
        BpxTpEdge& leftEdge = lineAt(left);

        BpxTpWire& wire = storage.CreateWire();
        wire.AddCoEdge(storage.CreateCoEdge(bottom, BpxOrientation::Forward));
        wire.AddCoEdge(storage.CreateCoEdge(rightEdge, BpxOrientation::Forward));
        wire.AddCoEdge(storage.CreateCoEdge(top, BpxOrientation::Reversed));
        wire.AddCoEdge(storage.CreateCoEdge(leftEdge, BpxOrientation::Reversed));

        BpxTpFace& strip = storage.CreateFace(
            surface, wire, BpxOrientation::Forward);
        compound.AddShape(strip);
    }

    return BpxOk(BpxShape(std::move(graph), &compound));
}

namespace
{

/// 点在外环折线上的位置（段号 + 段内参数）
struct OutlineHit
{
    std::size_t Segment = 0;
    double SegmentParameter = 0.0;
    BpxPoint2d Point{0.0, 0.0};
};

/// 在外环折线上定位点；命中 0 处或多处不同位置都失败
bool LocateOnOutline(
    const std::vector<BpxPoint2d>& outline,
    const BpxPoint2d& point,
    double linearTolerance,
    OutlineHit& hit)
{
    std::vector<OutlineHit> hits;

    const std::size_t count = outline.size();

    for (std::size_t i = 0; i < count; ++i)
    {
        const BpxPoint2d& a = outline[i];
        const BpxPoint2d& b = outline[(i + 1) % count];

        const double du = b.U() - a.U();
        const double dv = b.V() - a.V();
        const double lengthSquared = du * du + dv * dv;

        if (lengthSquared <= linearTolerance * linearTolerance)
        {
            continue;
        }

        const double ratio =
            ((point.U() - a.U()) * du + (point.V() - a.V()) * dv) / lengthSquared;

        if (ratio < -linearTolerance || ratio > 1.0 + linearTolerance)
        {
            continue;
        }

        const double clamped = ratio < 0.0 ? 0.0 : (ratio > 1.0 ? 1.0 : ratio);

        const BpxPoint2d projected(
            a.U() + du * clamped, a.V() + dv * clamped);

        const double distance = std::hypot(
            point.U() - projected.U(), point.V() - projected.V());

        if (distance > linearTolerance)
        {
            continue;
        }

        // 顶点处会同时命中相邻两段，重合位置只留一条
        bool duplicate = false;

        for (const OutlineHit& existing : hits)
        {
            if (std::hypot(existing.Point.U() - projected.U(),
                           existing.Point.V() - projected.V())
                <= linearTolerance)
            {
                duplicate = true;
                break;
            }
        }

        if (!duplicate)
        {
            hits.push_back(OutlineHit{i, clamped, projected});
        }
    }

    if (hits.size() != 1)
    {
        return false;
    }

    hit = hits.front();
    return true;
}

}  // namespace

BpxResult<BpxShape> BpxFaceTrimAlgo::SplitBySegment(
    const BpxTpFace& face,
    const BpxPoint3d& start,
    const BpxPoint3d& end,
    double linearTolerance)
{
    const double eps = linearTolerance > 0.0 ? linearTolerance : 1e-9;

    const BpxPlaneSurface* plane = dynamic_cast<const BpxPlaneSurface*>(&face.Surface());

    if (plane == nullptr)
    {
        return BpxFail<BpxShape>(BpxStatus::Unsupported);
    }

    const PlaneFrame frame = FrameOf(*plane);

    const double uu = BpxNsMath::Dot(frame.U, frame.U);
    const double uv = BpxNsMath::Dot(frame.U, frame.V);
    const double vv = BpxNsMath::Dot(frame.V, frame.V);

    if (std::fabs(uu - 1.0) > 1e-9 || std::fabs(vv - 1.0) > 1e-9
        || std::fabs(uv) > 1e-9)
    {
        return BpxFail<BpxShape>(BpxStatus::Unsupported);
    }

    std::vector<BpxPoint2d> outline;

    if (!OuterPolygon(face.OuterWire(), frame, outline) || outline.size() < 3)
    {
        return BpxFail<BpxShape>(BpxStatus::InvalidTopology);
    }

    const BpxPoint2d uvStart = ToUv(frame, start);
    const BpxPoint2d uvEnd = ToUv(frame, end);

    OutlineHit firstHit;
    OutlineHit secondHit;

    if (!LocateOnOutline(outline, uvStart, eps, firstHit)
        || !LocateOnOutline(outline, uvEnd, eps, secondHit))
    {
        return BpxFail<BpxShape>(BpxStatus::Unsupported);
    }

    if (firstHit.Segment == secondHit.Segment
        && std::fabs(firstHit.SegmentParameter - secondHit.SegmentParameter) <= eps)
    {
        return BpxFail<BpxShape>(BpxStatus::Unsupported);
    }

    // 线段中段必须在面内，否则这是一条面外/贴边的线
    const BpxPoint2d uvMid(
        (uvStart.U() + uvEnd.U()) * 0.5, (uvStart.V() + uvEnd.V()) * 0.5);

    if (!InsideLoop(outline, uvMid, eps))
    {
        return BpxFail<BpxShape>(BpxStatus::Unsupported);
    }

    const UvCrossing from{0.0, firstHit.Segment, firstHit.SegmentParameter, firstHit.Point};
    const UvCrossing to{0.0, secondHit.Segment, secondHit.SegmentParameter, secondHit.Point};

    const std::vector<BpxPoint2d> forward = ChainPoints(outline, from, to);
    const std::vector<BpxPoint2d> backward = ChainPoints(outline, to, from);

    if (forward.size() < 2 || backward.size() < 2)
    {
        return BpxFail<BpxShape>(BpxStatus::InvalidTopology);
    }

    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();
    BpxTpStorage& storage = graph->Storage();
    BpxHandle<BpxSurface3d> surface = face.Surface().Clone();

    VertexPool pool{ storage };
    pool.Tolerance = storage.Tolerance().linear;

    const std::vector<PcurveEdge> forwardEdges =
        AddChain(storage, pool, frame, forward, eps);
    const std::vector<PcurveEdge> backwardEdges =
        AddChain(storage, pool, frame, backward, eps);
    const std::vector<PcurveEdge> segmentEdges =
        AddChain(storage, pool, frame, {uvStart, uvEnd}, eps);

    if (forwardEdges.empty() || backwardEdges.empty() || segmentEdges.empty())
    {
        return BpxFail<BpxShape>(BpxStatus::InvalidTopology);
    }

    // 第一片：链 forward（起点→终点）+ 线段反向（终点→起点）
    BpxTpWire& firstWire = storage.CreateWire();
    AddChainCoEdges(storage, firstWire, forwardEdges, false);
    firstWire.AddCoEdge(storage.CreateCoEdge(
        *segmentEdges.front().Edge, BpxOrientation::Reversed,
        segmentEdges.front().PCurve->Clone()));

    BpxTpFace& firstFace = storage.CreateFace(
        surface, firstWire, face.Orientation());

    // 第二片：链 backward（终点→起点）+ 线段正向（起点→终点）
    BpxTpWire& secondWire = storage.CreateWire();
    AddChainCoEdges(storage, secondWire, backwardEdges, false);
    secondWire.AddCoEdge(storage.CreateCoEdge(
        *segmentEdges.front().Edge, BpxOrientation::Forward,
        segmentEdges.front().PCurve->Clone()));

    BpxTpFace& secondFace = storage.CreateFace(
        surface, secondWire, face.Orientation());

    for (std::size_t i = 0; i < face.InnerWireCount(); ++i)
    {
        firstFace.AddInnerWire(CloneWire(storage, face.GetInnerWire(i)));
        secondFace.AddInnerWire(CloneWire(storage, face.GetInnerWire(i)));
    }

    BpxTpCompound& compound = storage.CreateCompound();
    compound.AddShape(firstFace);
    compound.AddShape(secondFace);

    return BpxOk(BpxShape(std::move(graph), &compound));
}

}  // namespace BpxNsAlgorithms
