#ifndef LIBREPX_TESTS_SUPPORT_SUPPORT_H_INCLUDED
#define LIBREPX_TESTS_SUPPORT_SUPPORT_H_INCLUDED

//------------------------------------------------------------------------------
// 测试专用的形状装配夹具（inline，仅被 Tests/ 下的用例包含）
// 位于 Tests/Support/，随模块目录一起纳入包含路径，文件名为 Support.h
//
// 库里的建模入口只有 BpxMakeShape（基类）、BpxMakeExtrusion、BpxMakeCompound；
// 原先 BpxMakerUtil 里的 Make* 工厂只是「建图 + Create* + 包 BpxShape」的样板，
// 库内零消费，因此下沉为测试夹具，库不再对外暴露。
//------------------------------------------------------------------------------

#include "BpxCurve3d.h"
#include "BpxHandle.h"
#include "BpxLine3d.h"
#include "BpxPlaneSurface.h"
#include "BpxPoint3d.h"
#include "BpxShape.h"
#include "BpxSurface3d.h"
#include "BpxTpCoEdge.h"
#include "BpxTpCompound.h"
#include "BpxTpEdge.h"
#include "BpxTpFace.h"
#include "BpxTpGraph.h"
#include "BpxTpIndex.h"
#include "BpxTpShell.h"
#include "BpxTpSolid.h"
#include "BpxTpStorage.h"
#include "BpxTpVertex.h"
#include "BpxTpWire.h"
#include "BpxVector3d.h"

#include <algorithm>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace TestSupport
{

using namespace BpxNsFoundation;
using namespace BpxNsGeometry;
using namespace BpxNsTopology;
using namespace BpxNsShape;

/// 新边的线性容差（mm）
inline constexpr double kLinearTolerance = 1e-7;

/// 两点之差（BpxPoint3d 尚无减法运算）
inline BpxVector3d Delta(const BpxPoint3d& from, const BpxPoint3d& to)
{
    return BpxVector3d(
        to.X() - from.X(),
        to.Y() - from.Y(),
        to.Z() - from.Z());
}

/// 校验 BpxShape 的类型并取出拥有句柄；空形状或类型不符抛 std::invalid_argument
template <class T>
inline BpxHandle<T> RequireShape(
    const BpxShape& shape,
    BpxShapeType expected,
    const char* context)
{
    if (shape.IsNull())
    {
        throw std::invalid_argument(std::string(context) + ": shape is null");
    }

    if (shape.ShapeType() != expected)
    {
        throw std::invalid_argument(
            std::string(context) + ": shape has the wrong type");
    }

    return BpxHandle<T>(static_cast<T*>(shape.Get()));
}

/// 点列 → 折线线框（closed 为真时补一条回到首点的边）
inline BpxTpWire& MakePolylineWire(
    BpxTpStorage& storage,
    const std::vector<BpxPoint3d>& points,
    bool closed)
{
    if (points.size() < 2)
    {
        throw std::invalid_argument("MakePolylineWire: at least two points are required");
    }

    BpxTpWire& wire = storage.CreateWire();

    std::vector<BpxTpVertex*> vertices;
    vertices.reserve(points.size());

    for (const BpxPoint3d& point : points)
    {
        vertices.push_back(&storage.CreateVertex(point));
    }

    const std::size_t count = vertices.size();
    const std::size_t segments = closed ? count : count - 1;

    for (std::size_t i = 0; i < segments; ++i)
    {
        const std::size_t j = (i + 1) % count;

        BpxTpEdge& edge = storage.CreateEdge(
            BpxMakeHandle<BpxLine3d>(points[i], Delta(points[i], points[j])),
            *vertices[i],
            *vertices[j],
            0.0,
            1.0,
            BpxOrientation::Forward,
            kLinearTolerance);

        BpxTpCoEdge& coEdge = storage.CreateCoEdge(edge, BpxOrientation::Forward);

        storage.AddCoEdge(wire, coEdge);
    }

    return wire;
}

/// 外环点列 + 内环点列 → 平面面
inline BpxTpFace& MakePlanarFace(
    BpxTpStorage& storage,
    const std::vector<BpxPoint3d>& outer,
    const std::vector<std::vector<BpxPoint3d>>& inner)
{
    if (outer.size() < 3)
    {
        throw std::invalid_argument("MakePlanarFace: outer loop needs at least three points");
    }

    BpxTpWire& outerWire = MakePolylineWire(storage, outer, true);

    const BpxPoint3d& origin = outer[0];
    // 参数基必须是单位正交基：u、v 即毫米坐标
    const BpxVector3d uDirection = Delta(origin, outer[1]).Normalized();
    BpxVector3d vRaw = Delta(origin, outer[2]);
    const double along =
        vRaw.X() * uDirection.X()
        + vRaw.Y() * uDirection.Y()
        + vRaw.Z() * uDirection.Z();
    vRaw = (vRaw - uDirection * along).Normalized();

    auto surface = BpxMakeHandle<BpxPlaneSurface>(
        origin, uDirection, vRaw);

    BpxTpFace& face = storage.CreateFace(
        std::move(surface), outerWire, BpxOrientation::Forward);

    for (const std::vector<BpxPoint3d>& loop : inner)
    {
        BpxTpWire& innerWire = MakePolylineWire(storage, loop, true);
        face.AddInnerWire(BpxHandle<BpxTpWire>(&innerWire));
    }

    return face;
}

/// 一组面环点列 → 壳
inline BpxTpShell& MakeShell(
    BpxTpStorage& storage,
    const std::vector<std::vector<BpxPoint3d>>& faces)
{
    BpxTpShell& shell = storage.CreateShell();

    for (const std::vector<BpxPoint3d>& loop : faces)
    {
        BpxTpFace& face = MakePlanarFace(storage, loop, {});
        shell.AddFace(BpxHandle<BpxTpFace>(&face));
    }

    return shell;
}

namespace detail
{

inline BpxHandle<BpxCurve3d> CloneCurveOrThrow(
    const BpxCurve3d& curve,
    const char* context)
{
    BpxHandle<BpxCurve3d> cloned = curve.Clone();

    if (cloned.IsNull())
    {
        throw std::invalid_argument(std::string(context) + ": curve clone failed");
    }

    return cloned;
}

inline BpxShape Wrap(BpxHandle<BpxTpGraph> graph, void* entity)
{
    return BpxShape(std::move(graph), static_cast<BpxTpShape*>(entity));
}

}  // namespace detail

/// 点 → 独立顶点形状
inline BpxShape MakeVertex(const BpxPoint3d& point)
{
    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();
    BpxTpVertex& vertex = graph->Storage().CreateVertex(point);
    return detail::Wrap(std::move(graph), &vertex);
}

/// 两点 → 直线边形状
inline BpxShape MakeLineEdge(const BpxPoint3d& start, const BpxPoint3d& end)
{
    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();
    BpxTpStorage& storage = graph->Storage();

    BpxTpVertex& startVertex = storage.CreateVertex(start);
    BpxTpVertex& endVertex = storage.CreateVertex(end);

    BpxTpEdge& edge = storage.CreateEdge(
        BpxMakeHandle<BpxLine3d>(start, Delta(start, end)),
        startVertex, endVertex, 0.0, 1.0,
        BpxOrientation::Forward, kLinearTolerance);

    return detail::Wrap(std::move(graph), &edge);
}

/// 曲线 + 参数区间 → 边形状（曲线被 Clone 进新图）
inline BpxShape MakeCurveEdge(const BpxCurve3d& curve, double first, double last)
{
    BpxHandle<BpxCurve3d> cloned = detail::CloneCurveOrThrow(curve, "MakeCurveEdge");

    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();
    BpxTpStorage& storage = graph->Storage();

    BpxTpVertex& startVertex = storage.CreateVertex(cloned->Value(first));
    BpxTpVertex& endVertex = storage.CreateVertex(cloned->Value(last));

    BpxTpEdge& edge = storage.CreateEdge(
        std::move(cloned), startVertex, endVertex, first, last,
        BpxOrientation::Forward, kLinearTolerance);

    return detail::Wrap(std::move(graph), &edge);
}

/// 已有两端点形状 + 曲线 → 边形状（端点形状跨图合法）
inline BpxShape MakeEdge(
    const BpxShape& startVertex,
    const BpxShape& endVertex,
    const BpxCurve3d& curve,
    double first,
    double last)
{
    BpxHandle<BpxTpVertex> start =
        RequireShape<BpxTpVertex>(startVertex, BpxShapeType::Vertex, "MakeEdge: startVertex");
    BpxHandle<BpxTpVertex> end =
        RequireShape<BpxTpVertex>(endVertex, BpxShapeType::Vertex, "MakeEdge: endVertex");

    BpxHandle<BpxCurve3d> cloned = detail::CloneCurveOrThrow(curve, "MakeEdge");

    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();

    BpxTpEdge& edge = graph->Storage().CreateEdge(
        std::move(cloned), std::move(start), std::move(end), first, last,
        BpxOrientation::Forward, kLinearTolerance);

    return detail::Wrap(std::move(graph), &edge);
}

/// 两点 → 直线边 + 共边形状
inline BpxShape MakeCoEdge(const BpxPoint3d& start, const BpxPoint3d& end, bool reversed = false)
{
    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();
    BpxTpStorage& storage = graph->Storage();

    BpxTpVertex& startVertex = storage.CreateVertex(start);
    BpxTpVertex& endVertex = storage.CreateVertex(end);

    BpxTpEdge& edge = storage.CreateEdge(
        BpxMakeHandle<BpxLine3d>(start, Delta(start, end)),
        startVertex, endVertex, 0.0, 1.0,
        BpxOrientation::Forward, kLinearTolerance);

    BpxTpCoEdge& coEdge = storage.CreateCoEdge(
        edge, reversed ? BpxOrientation::Reversed : BpxOrientation::Forward);

    return detail::Wrap(std::move(graph), &coEdge);
}

/// 已有边形状 → 共边形状
inline BpxShape MakeCoEdge(
    const BpxShape& edge,
    BpxOrientation orientation = BpxOrientation::Forward)
{
    BpxHandle<BpxTpEdge> edgeHandle =
        RequireShape<BpxTpEdge>(edge, BpxShapeType::Edge, "MakeCoEdge: edge");

    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();

    BpxTpCoEdge& coEdge =
        graph->Storage().CreateCoEdge(std::move(edgeHandle), orientation);

    return detail::Wrap(std::move(graph), &coEdge);
}

/// 点列 → 线框形状
inline BpxShape MakeWire(const std::vector<BpxPoint3d>& points, bool closed = false)
{
    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();
    BpxTpWire& wire = MakePolylineWire(graph->Storage(), points, closed);
    return detail::Wrap(std::move(graph), &wire);
}

/// 有序边序列 → 线框形状（方向按连通性推断）
inline BpxShape MakeWire(std::vector<BpxShape> edges, bool closed = false)
{
    if (edges.empty())
    {
        throw std::invalid_argument("MakeWire: at least one edge is required");
    }

    std::vector<BpxHandle<BpxTpEdge>> edgeHandles;
    edgeHandles.reserve(edges.size());

    for (const BpxShape& edge : edges)
    {
        edgeHandles.push_back(
            RequireShape<BpxTpEdge>(edge, BpxShapeType::Edge, "MakeWire: edge"));
    }

    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();
    BpxTpStorage& storage = graph->Storage();

    BpxTpWire& wire = storage.CreateWire();

    const BpxTpVertex* previousEnd = nullptr;

    for (BpxHandle<BpxTpEdge>& edgeHandle : edgeHandles)
    {
        BpxOrientation orientation = BpxOrientation::Forward;

        if (previousEnd != nullptr)
        {
            if (&edgeHandle->StartVertex() == previousEnd)
            {
                orientation = BpxOrientation::Forward;
            }
            else if (&edgeHandle->EndVertex() == previousEnd)
            {
                orientation = BpxOrientation::Reversed;
            }
            else
            {
                throw std::invalid_argument("MakeWire: edges are not connected in order");
            }
        }

        BpxTpCoEdge& coEdge = storage.CreateCoEdge(std::move(edgeHandle), orientation);
        storage.AddCoEdge(wire, coEdge);
        previousEnd = &coEdge.EndVertex();
    }

    if (closed && !wire.IsClosed())
    {
        throw std::invalid_argument("MakeWire: closed wire requires a closed edge chain");
    }

    return detail::Wrap(std::move(graph), &wire);
}

/// 外环点列 + 内环点列 → 平面面形状
inline BpxShape MakePlanarFace(
    const std::vector<BpxPoint3d>& outer,
    const std::vector<std::vector<BpxPoint3d>>& inner = {})
{
    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();
    BpxTpFace& face = MakePlanarFace(graph->Storage(), outer, inner);
    return detail::Wrap(std::move(graph), &face);
}

/// 曲面 + 外/内环线框形状 → 面形状
inline BpxShape MakeFace(
    BpxHandle<BpxSurface3d> surface,
    const BpxShape& outerWire,
    std::vector<BpxShape> innerWires = {})
{
    if (surface.IsNull())
    {
        throw std::invalid_argument("MakeFace: surface cannot be null");
    }

    BpxHandle<BpxTpWire> outer =
        RequireShape<BpxTpWire>(outerWire, BpxShapeType::Wire, "MakeFace: outerWire");

    std::vector<BpxHandle<BpxTpWire>> inners;
    inners.reserve(innerWires.size());

    for (const BpxShape& innerWire : innerWires)
    {
        inners.push_back(
            RequireShape<BpxTpWire>(innerWire, BpxShapeType::Wire, "MakeFace: innerWire"));
    }

    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();

    BpxTpFace& face = graph->Storage().CreateFace(
        std::move(surface), std::move(outer), BpxOrientation::Forward);

    for (BpxHandle<BpxTpWire>& inner : inners)
    {
        face.AddInnerWire(std::move(inner));
    }

    return detail::Wrap(std::move(graph), &face);
}

/// 面环点列 → 壳形状
inline BpxShape MakeShell(const std::vector<std::vector<BpxPoint3d>>& faces)
{
    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();
    BpxTpShell& shell = MakeShell(graph->Storage(), faces);
    return detail::Wrap(std::move(graph), &shell);
}

/// 面形状序列 → 壳形状；closed 为真时校验闭合流形
inline BpxShape MakeShell(std::vector<BpxShape> faces, bool closed = false)
{
    std::vector<BpxHandle<BpxTpFace>> faceHandles;
    faceHandles.reserve(faces.size());

    for (const BpxShape& face : faces)
    {
        faceHandles.push_back(
            RequireShape<BpxTpFace>(face, BpxShapeType::Face, "MakeShell: face"));
    }

    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();
    BpxTpStorage& storage = graph->Storage();

    BpxTpShell& shell = storage.CreateShell();

    for (BpxHandle<BpxTpFace>& face : faceHandles)
    {
        shell.AddFace(std::move(face));
    }

    if (closed)
    {
        BpxTpIndex& index = graph->Index();
        index.Rebuild(shell);

        if (!index.IsClosedManifoldShell(shell))
        {
            throw std::invalid_argument(
                "MakeShell: faces do not form a closed manifold shell");
        }
    }

    return detail::Wrap(std::move(graph), &shell);
}

/// 面环点列 → 体形状
inline BpxShape MakeSolid(const std::vector<std::vector<BpxPoint3d>>& faces)
{
    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();
    BpxTpStorage& storage = graph->Storage();

    BpxTpShell& shell = MakeShell(storage, faces);
    BpxTpSolid& solid = storage.CreateSolid(shell);

    return detail::Wrap(std::move(graph), &solid);
}

/// 外壳（+ 内壳）形状 → 体形状
inline BpxShape MakeSolid(
    const BpxShape& outerShell,
    std::vector<BpxShape> innerShells = {})
{
    BpxHandle<BpxTpShell> outer =
        RequireShape<BpxTpShell>(outerShell, BpxShapeType::Shell, "MakeSolid: outerShell");

    std::vector<BpxHandle<BpxTpShell>> inners;
    inners.reserve(innerShells.size());

    for (const BpxShape& innerShell : innerShells)
    {
        inners.push_back(
            RequireShape<BpxTpShell>(innerShell, BpxShapeType::Shell, "MakeSolid: innerShell"));
    }

    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();
    BpxTpStorage& storage = graph->Storage();

    BpxTpSolid& solid = storage.CreateSolid(std::move(outer));

    for (BpxHandle<BpxTpShell>& inner : inners)
    {
        solid.AddInnerShell(std::move(inner));
    }

    return detail::Wrap(std::move(graph), &solid);
}

/// 若干形状 → 复合体形状（可跨图；正式入口见 BpxMakeCompound）
inline BpxShape MakeCompound(std::vector<BpxShape> shapes)
{
    if (shapes.empty())
    {
        return BpxShape();
    }

    for (const BpxShape& shape : shapes)
    {
        if (shape.IsNull())
        {
            throw std::invalid_argument("MakeCompound: child shape is null");
        }
    }

    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();
    BpxTpCompound& compound = graph->Storage().CreateCompound();

    for (BpxShape& shape : shapes)
    {
        compound.AddShape(BpxHandle<BpxTpShape>(
            static_cast<BpxTpShape*>(shape.Get())));
    }

    return detail::Wrap(std::move(graph), &compound);
}

/// 两块 10×10 平面面共用一条直棱的夹具（棱从 (0,0,0) 到 (0,-10,0)）
struct SharedEdgeCorner
{
    BpxHandle<BpxTpGraph> Graph;
    BpxTpFace* First = nullptr;
    BpxTpFace* Second = nullptr;
    BpxTpEdge* Shared = nullptr;
};

inline SharedEdgeCorner MakeSharedEdgeCorner()
{
    SharedEdgeCorner corner;
    corner.Graph = BpxMakeHandle<BpxTpGraph>();
    BpxTpStorage& storage = corner.Graph->Storage();

    const double tolerance = kLinearTolerance;

    BpxTpVertex& v0 = storage.CreateVertex(BpxPoint3d(0.0, 0.0, 0.0));
    BpxTpVertex& v1 = storage.CreateVertex(BpxPoint3d(-10.0, 0.0, 0.0));
    BpxTpVertex& v2 = storage.CreateVertex(BpxPoint3d(-10.0, -10.0, 0.0));
    BpxTpVertex& v3 = storage.CreateVertex(BpxPoint3d(0.0, -10.0, 0.0));
    BpxTpVertex& v4 = storage.CreateVertex(BpxPoint3d(0.0, -10.0, -10.0));
    BpxTpVertex& v5 = storage.CreateVertex(BpxPoint3d(0.0, 0.0, -10.0));

    corner.Shared = &storage.CreateEdge(
        BpxMakeHandle<BpxLine3d>(BpxPoint3d(0.0, 0.0, 0.0),
                                 BpxVector3d(0.0, -1.0, 0.0)),
        v0, v3, 0.0, 10.0, BpxOrientation::Forward, tolerance);

    BpxTpEdge& e1 = storage.CreateEdge(
        BpxMakeHandle<BpxLine3d>(BpxPoint3d(0.0, 0.0, 0.0),
                                 BpxVector3d(-1.0, 0.0, 0.0)),
        v0, v1, 0.0, 10.0, BpxOrientation::Forward, tolerance);

    BpxTpEdge& e2 = storage.CreateEdge(
        BpxMakeHandle<BpxLine3d>(BpxPoint3d(-10.0, 0.0, 0.0),
                                 BpxVector3d(0.0, -1.0, 0.0)),
        v1, v2, 0.0, 10.0, BpxOrientation::Forward, tolerance);

    BpxTpEdge& e3 = storage.CreateEdge(
        BpxMakeHandle<BpxLine3d>(BpxPoint3d(-10.0, -10.0, 0.0),
                                 BpxVector3d(1.0, 0.0, 0.0)),
        v2, v3, 0.0, 10.0, BpxOrientation::Forward, tolerance);

    BpxTpWire& wireA = storage.CreateWire();
    wireA.AddCoEdge(storage.CreateCoEdge(e1, BpxOrientation::Forward));
    wireA.AddCoEdge(storage.CreateCoEdge(e2, BpxOrientation::Forward));
    wireA.AddCoEdge(storage.CreateCoEdge(e3, BpxOrientation::Forward));
    wireA.AddCoEdge(storage.CreateCoEdge(
        *corner.Shared, BpxOrientation::Reversed));

    corner.First = &storage.CreateFace(
        BpxMakeHandle<BpxPlaneSurface>(BpxPoint3d(0.0, 0.0, 0.0),
                                       BpxVector3d(-1.0, 0.0, 0.0),
                                       BpxVector3d(0.0, -1.0, 0.0)),
        wireA, BpxOrientation::Forward);

    BpxTpEdge& e4 = storage.CreateEdge(
        BpxMakeHandle<BpxLine3d>(BpxPoint3d(0.0, -10.0, 0.0),
                                 BpxVector3d(0.0, 0.0, -1.0)),
        v3, v4, 0.0, 10.0, BpxOrientation::Forward, tolerance);

    BpxTpEdge& e5 = storage.CreateEdge(
        BpxMakeHandle<BpxLine3d>(BpxPoint3d(0.0, -10.0, -10.0),
                                 BpxVector3d(0.0, 1.0, 0.0)),
        v4, v5, 0.0, 10.0, BpxOrientation::Forward, tolerance);

    BpxTpEdge& e6 = storage.CreateEdge(
        BpxMakeHandle<BpxLine3d>(BpxPoint3d(0.0, 0.0, -10.0),
                                 BpxVector3d(0.0, 0.0, 1.0)),
        v5, v0, 0.0, 10.0, BpxOrientation::Forward, tolerance);

    BpxTpWire& wireB = storage.CreateWire();
    wireB.AddCoEdge(storage.CreateCoEdge(
        *corner.Shared, BpxOrientation::Forward));
    wireB.AddCoEdge(storage.CreateCoEdge(e4, BpxOrientation::Forward));
    wireB.AddCoEdge(storage.CreateCoEdge(e5, BpxOrientation::Forward));
    wireB.AddCoEdge(storage.CreateCoEdge(e6, BpxOrientation::Forward));

    corner.Second = &storage.CreateFace(
        BpxMakeHandle<BpxPlaneSurface>(BpxPoint3d(0.0, 0.0, 0.0),
                                       BpxVector3d(0.0, -1.0, 0.0),
                                       BpxVector3d(0.0, 0.0, -1.0)),
        wireB, BpxOrientation::Forward);

    return corner;
}

/// 先重建索引再判定闭合流形（BpxTpIndex 只在同一壳上 Rebuild 过才有结论）
inline bool IsClosedManifold(const BpxShape& shape, const BpxTpShell& shell)
{
    BpxTpIndex& index = shape.Rep()->Index();
    index.Rebuild(shell);
    return index.IsClosedManifoldShell(shell);
}

}  // namespace TestSupport
#endif  // LIBREPX_TESTS_SUPPORT_SUPPORT_H_INCLUDED
