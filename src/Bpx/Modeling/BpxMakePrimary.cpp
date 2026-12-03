#include "BpxMakePrimary.h"

#include "BpxLine3d.h"
#include "BpxMath.h"
#include "BpxPlaneSurface.h"
#include "BpxTolerance.h"
#include "BpxTpCoEdge.h"
#include "BpxTpCompound.h"
#include "BpxTpEdge.h"
#include "BpxTpFace.h"
#include "BpxTpStorage.h"
#include "BpxTpVertex.h"
#include "BpxTpWire.h"

#include <cmath>
#include <stdexcept>
#include <string>
#include "BpxNs.h"

namespace BpxNsModeling
{

using namespace BpxNsMath;

namespace
{

BpxTpVertex& FindOrCreateVertex(
    BpxTpStorage& storage,
    double tolerance,
    const BpxPoint3d& point)
{
    for (const auto& entry : storage.Vertices())
    {
        BpxTpVertex* vertex = const_cast<BpxTpVertex*>(entry.second.Get());

        if (vertex->Point().Distance2(point) <= tolerance)
        {
            return *vertex;
        }
    }

    return storage.CreateVertex(point);
}

BpxTpEdge* FindLineByEndpoints(
    BpxTpStorage& storage,
    double tolerance,
    const BpxPoint3d& start,
    const BpxPoint3d& end)
{
    for (const auto& entry : storage.Edges())
    {
        BpxTpEdge* edge = const_cast<BpxTpEdge*>(entry.second.Get());

        const BpxPoint3d& first = edge->StartVertex().Point();
        const BpxPoint3d& last = edge->EndVertex().Point();

        const bool forward = first.Distance2(start) <= tolerance
            && last.Distance2(end) <= tolerance;

        const bool reversed = first.Distance2(end) <= tolerance
            && last.Distance2(start) <= tolerance;

        if (forward || reversed)
        {
            return edge;
        }
    }

    return nullptr;
}

BpxTpEdge& FindOrCreateLine(
    BpxTpStorage& storage,
    double tolerance,
    BpxTpVertex& start,
    BpxTpVertex& end)
{
    if (start.Point().Distance2(end.Point()) <= tolerance)
    {
        throw std::invalid_argument(
            "BpxMakePrimary: adjacent points coincide");
    }

    if (BpxTpEdge* existing =
            FindLineByEndpoints(storage, tolerance, start.Point(), end.Point()))
    {
        return *existing;
    }

    const BpxPoint3d& from = start.Point();
    const BpxPoint3d& to = end.Point();

    BpxVector3d delta(to.X() - from.X(),
                      to.Y() - from.Y(),
                      to.Z() - from.Z());

    const double length = delta.Length();
    const BpxVector3d direction = delta * (1.0 / length);

    BpxHandle<BpxLine3d> curve = BpxMakeHandle<BpxLine3d>(from, direction);

    return storage.CreateEdge(
        curve, start, end, 0.0, length, BpxOrientation::Forward, tolerance);
}

/// 去掉闭合点列末尾与首点重合的那个点
std::vector<BpxPoint3d> TrimClosingPoint(
    const std::vector<BpxPoint3d>& points,
    bool closed,
    double tolerance)
{
    std::vector<BpxPoint3d> trimmed = points;

    if (closed && trimmed.size() >= 2
        && trimmed.front().Distance2(trimmed.back()) <= tolerance)
    {
        trimmed.pop_back();
    }

    return trimmed;
}

BpxResult<BpxShape> FailUnsupported()
{
    return BpxFail<BpxShape>(BpxStatus::Unsupported);
}

/// 按线框绕向拟合平面：基点为各顶点的形心，u 为第一条边方向，v 由法向与 u 叉乘得到
bool FitPlane(
    const BpxTpWire& wire,
    double tolerance,
    BpxPoint3d& origin,
    BpxVector3d& u,
    BpxVector3d& v)
{
    const std::size_t count = wire.CoEdgeCount();

    if (count < 3)
    {
        return false;
    }

    std::vector<BpxPoint3d> points;
    points.reserve(count);

    for (std::size_t i = 0; i < count; ++i)
    {
        const BpxTpEdge& edge = wire.GetCoEdge(i).GetEdge();
        points.push_back(edge.Curve().Value(edge.FirstParameter()));
    }

    double sx = 0.0;
    double sy = 0.0;
    double sz = 0.0;

    for (const BpxPoint3d& point : points)
    {
        sx += point.X();
        sy += point.Y();
        sz += point.Z();
    }

    const double scale = 1.0 / static_cast<double>(count);

    origin = BpxPoint3d(sx * scale, sy * scale, sz * scale);

    BpxVector3d normal(0.0, 0.0, 0.0);

    for (std::size_t i = 0; i < count; ++i)
    {
        const BpxPoint3d& current = points[i];
        const BpxPoint3d& next = points[(i + 1) % count];

        const BpxVector3d a(current.X() - origin.X(),
                            current.Y() - origin.Y(),
                            current.Z() - origin.Z());

        const BpxVector3d b(next.X() - origin.X(),
                            next.Y() - origin.Y(),
                            next.Z() - origin.Z());

        normal = Add(normal, a.Cross(b));
    }

    if (!(normal.Length() > tolerance))
    {
        return false;
    }

    u = BpxVector3d(0.0, 0.0, 0.0);

    for (std::size_t i = 0; i < count; ++i)
    {
        const BpxPoint3d& current = points[i];
        const BpxPoint3d& next = points[(i + 1) % count];

        const BpxVector3d edge(next.X() - current.X(),
                               next.Y() - current.Y(),
                               next.Z() - current.Z());

        if (edge.Length() > tolerance)
        {
            u = edge.Normalized();
            break;
        }
    }

    if (!(u.Length() > 0.0))
    {
        return false;
    }

    const BpxVector3d unitNormal = normal.Normalized();

    // u x v = normal，因此 v = normal x u
    v = unitNormal.Cross(u);

    return v.Length() > tolerance;
}

}  // namespace

BpxMakePrimary::BpxMakePrimary()
    : BpxMakePrimary(BpxDefaultTolerance().linear)
{
}

BpxMakePrimary::BpxMakePrimary(double linearTolerance)
{
    UseOwnGraph(linearTolerance);
}

BpxMakePrimary::BpxMakePrimary(const BpxHandle<BpxTpGraph>& graph)
{
    UseGraph(graph);
}

BpxMakePrimary::BpxMakePrimary(
    const BpxHandle<BpxTpGraph>& graph,
    double linearTolerance)
{
    UseGraph(graph);

    if (linearTolerance > 0.0)
    {
        m_LinearTolerance = linearTolerance;
    }
}

BpxMakePrimary::BpxMakePrimary(const BpxPoint3d& point)
    : BpxMakePrimary()
{
    m_Input = Input::Point;
    m_Start = point;
}

BpxMakePrimary::BpxMakePrimary(
    const BpxHandle<BpxTpGraph>& graph,
    const BpxPoint3d& point)
    : BpxMakePrimary(graph)
{
    m_Input = Input::Point;
    m_Start = point;
}

BpxMakePrimary::BpxMakePrimary(
    const BpxPoint3d& start,
    const BpxPoint3d& end)
    : BpxMakePrimary()
{
    m_Input = Input::Segment;
    m_Start = start;
    m_End = end;
}

BpxMakePrimary::BpxMakePrimary(
    const BpxHandle<BpxTpGraph>& graph,
    const BpxPoint3d& start,
    const BpxPoint3d& end)
    : BpxMakePrimary(graph)
{
    m_Input = Input::Segment;
    m_Start = start;
    m_End = end;
}

BpxMakePrimary::BpxMakePrimary(
    const std::vector<BpxPoint3d>& points,
    bool closed)
    : BpxMakePrimary()
{
    m_Input = points.size() == 2 ? Input::Segment : Input::Polyline;

    if (m_Input == Input::Segment)
    {
        m_Start = points[0];
        m_End = points[1];
    }

    m_Points = points;
    m_Closed = closed;
}

BpxMakePrimary::BpxMakePrimary(
    const BpxHandle<BpxTpGraph>& graph,
    const std::vector<BpxPoint3d>& points,
    bool closed)
    : BpxMakePrimary(graph)
{
    m_Input = points.size() == 2 ? Input::Segment : Input::Polyline;

    if (m_Input == Input::Segment)
    {
        m_Start = points[0];
        m_End = points[1];
    }

    m_Points = points;
    m_Closed = closed;
}

BpxMakePrimary::BpxMakePrimary(
    const BpxHandle<BpxCurve3d>& curve,
    double firstParameter,
    double lastParameter)
    : BpxMakePrimary()
{
    m_Input = Input::Curve;
    m_Curve = curve;
    m_FirstParameter = firstParameter;
    m_LastParameter = lastParameter;
}

BpxMakePrimary::BpxMakePrimary(
    const BpxHandle<BpxTpGraph>& graph,
    const BpxHandle<BpxCurve3d>& curve,
    double firstParameter,
    double lastParameter)
    : BpxMakePrimary(graph)
{
    m_Input = Input::Curve;
    m_Curve = curve;
    m_FirstParameter = firstParameter;
    m_LastParameter = lastParameter;
}

BpxMakePrimary::BpxMakePrimary(const BpxShape& wire)
    : BpxMakePrimary(wire, BpxHandle<BpxPlaneSurface>())
{
}

BpxMakePrimary::BpxMakePrimary(
    const BpxShape& wire,
    const BpxHandle<BpxPlaneSurface>& plane)
{
    if (wire.IsNull() || wire.ShapeType() != BpxShapeType::Wire
        || wire.Rep() == nullptr)
    {
        throw std::invalid_argument(
            "BpxMakePrimary: face needs a wire with a graph");
    }

    UseGraph(BpxHandle<BpxTpGraph>(wire.Rep()));

    m_Input = Input::Wire;
    m_Wire = wire;
    m_Plane = plane;
}

BpxMakePrimary::BpxMakePrimary(
    const BpxShape& wire,
    const BpxPoint3d& origin,
    const BpxVector3d& u,
    const BpxVector3d& v)
    : BpxMakePrimary(wire, BpxMakeHandle<BpxPlaneSurface>(origin, u, v))
{
}

BpxMakePrimary::BpxMakePrimary(const std::vector<BpxShape>& shapes)
    : BpxMakePrimary()
{
    if (shapes.empty())
    {
        throw std::invalid_argument(
            "BpxMakePrimary: compound needs at least one shape");
    }

    const BpxShape& first = shapes.front();

    if (first.IsNull() || first.Rep() == nullptr)
    {
        throw std::invalid_argument(
            "BpxMakePrimary: compound member has no graph");
    }

    UseGraph(BpxHandle<BpxTpGraph>(first.Rep()));

    m_Input = Input::Shapes;
    m_Shapes = shapes;
}

void BpxMakePrimary::UseGraph(const BpxHandle<BpxTpGraph>& graph)
{
    if (graph.IsNull())
    {
        throw std::invalid_argument("BpxMakePrimary: graph is null");
    }

    m_Graph = graph;
    m_Storage = &m_Graph->Storage();

    const BpxTolerance& tolerance = m_Storage->Tolerance();

    m_LinearTolerance = tolerance.IsValid() ? tolerance.linear
                                            : BpxDefaultTolerance().linear;
}

void BpxMakePrimary::UseOwnGraph(double linearTolerance)
{
    m_Graph = BpxMakeHandle<BpxTpGraph>();
    m_Storage = &m_Graph->Storage();

    m_LinearTolerance = linearTolerance > 0.0 ? linearTolerance
                                             : BpxDefaultTolerance().linear;
}

BpxResult<BpxShape> BpxMakePrimary::Make() const noexcept
{
    try
    {
        return const_cast<BpxMakePrimary*>(this)->Build();
    }
    catch (...)
    {
        return BpxFail<BpxShape>(BpxStatus::InvalidTopology);
    }
}

BpxShape BpxMakePrimary::Shape() const noexcept
{
    BpxResult<BpxShape> built = Make();

    return built.IsOk() ? built.Value() : BpxShape();
}

BpxResult<BpxShape> BpxMakePrimary::Build()
{
    if (!m_Shape.IsNull())
    {
        return BpxOk(*m_Shape);
    }

    BpxResult<BpxShape> built = BpxFail<BpxShape>(BpxStatus::InvalidTopology);

    switch (m_Input)
    {
    case Input::Empty:
        return BpxFail<BpxShape>(BpxStatus::EmptyShape);

    case Input::Point:
        built = BuildVertex();
        break;

    case Input::Segment:
    case Input::Curve:
        built = BuildEdge();
        break;

    case Input::Polyline:
        built = BuildWire();
        break;

    case Input::Wire:
        built = BuildFace();
        break;

    case Input::Shapes:
        built = BuildCompound();
        break;
    }

    if (built.IsOk())
    {
        m_Shape = BpxMakeHandle<BpxShape>(built.Value());
    }

    return built;
}

BpxResult<BpxShape> BpxMakePrimary::BuildVertex()
{
    BpxTpVertex& vertex =
        FindOrCreateVertex(*m_Storage, m_LinearTolerance, m_Start);

    return BpxOk(BpxShape(m_Graph, &vertex));
}

BpxResult<BpxShape> BpxMakePrimary::BuildEdge()
{
    if (m_Input == Input::Curve)
    {
        if (m_Curve.IsNull())
        {
            return BpxFail<BpxShape>(BpxStatus::InvalidInput);
        }

        if (!(m_LastParameter > m_FirstParameter))
        {
            return BpxFail<BpxShape>(BpxStatus::InvalidInput);
        }

        BpxTpVertex& start = FindOrCreateVertex(
            *m_Storage, m_LinearTolerance, m_Curve->Value(m_FirstParameter));

        BpxTpVertex& end = FindOrCreateVertex(
            *m_Storage, m_LinearTolerance, m_Curve->Value(m_LastParameter));

        if (start.Point().Distance2(end.Point()) <= m_LinearTolerance)
        {
            return BpxFail<BpxShape>(BpxStatus::InvalidInput);
        }

        BpxTpEdge& edge = m_Storage->CreateEdge(
            m_Curve, start, end, m_FirstParameter, m_LastParameter,
            BpxOrientation::Forward, m_LinearTolerance);

        return BpxOk(BpxShape(m_Graph, &edge));
    }

    if (m_Start.Distance2(m_End) <= m_LinearTolerance)
    {
        return BpxFail<BpxShape>(BpxStatus::InvalidInput);
    }

    BpxTpVertex& start =
        FindOrCreateVertex(*m_Storage, m_LinearTolerance, m_Start);

    BpxTpVertex& end =
        FindOrCreateVertex(*m_Storage, m_LinearTolerance, m_End);

    BpxTpEdge& edge = FindOrCreateLine(*m_Storage, m_LinearTolerance, start, end);

    return BpxOk(BpxShape(m_Graph, &edge));
}

BpxResult<BpxShape> BpxMakePrimary::BuildWire()
{
    const std::vector<BpxPoint3d> points =
        TrimClosingPoint(m_Points, m_Closed, m_LinearTolerance);

    const std::size_t needed = m_Closed ? 3u : 2u;

    if (points.size() < needed)
    {
        return BpxFail<BpxShape>(BpxStatus::InvalidInput);
    }

    BpxTpWire& wire = m_Storage->CreateWire();

    const std::size_t segmentCount =
        m_Closed ? points.size() : points.size() - 1;

    for (std::size_t i = 0; i < segmentCount; ++i)
    {
        const BpxPoint3d& fromPoint = points[i];
        const BpxPoint3d& toPoint = points[(i + 1) % points.size()];

        if (fromPoint.Distance2(toPoint) <= m_LinearTolerance)
        {
            return BpxFail<BpxShape>(BpxStatus::InvalidInput);
        }

        BpxTpVertex& from =
            FindOrCreateVertex(*m_Storage, m_LinearTolerance, fromPoint);

        BpxTpVertex& to =
            FindOrCreateVertex(*m_Storage, m_LinearTolerance, toPoint);

        BpxTpEdge& line =
            FindOrCreateLine(*m_Storage, m_LinearTolerance, from, to);

        const BpxOrientation orientation = line.StartVertex().IsSame(from)
            ? BpxOrientation::Forward
            : BpxOrientation::Reversed;

        wire.AddCoEdge(m_Storage->CreateCoEdge(line, orientation));
    }

    return BpxOk(BpxShape(m_Graph, &wire));
}

BpxResult<BpxShape> BpxMakePrimary::BuildFace()
{
    if (m_Wire.IsNull() || m_Wire.ShapeType() != BpxShapeType::Wire)
    {
        return BpxFail<BpxShape>(BpxStatus::InvalidTopology);
    }

    if (m_Wire.Rep() != m_Graph.Get() || m_Wire.Get() == nullptr)
    {
        return BpxFail<BpxShape>(BpxStatus::InvalidTopology);
    }

    BpxTpWire& wire = static_cast<BpxTpWire&>(*m_Wire.Get());

    BpxHandle<BpxPlaneSurface> plane = m_Plane;

    if (plane.IsNull())
    {
        BpxPoint3d origin(0.0, 0.0, 0.0);
        BpxVector3d u(0.0, 0.0, 0.0);
        BpxVector3d v(0.0, 0.0, 0.0);

        if (!FitPlane(wire, m_LinearTolerance, origin, u, v))
        {
            return FailUnsupported();
        }

        plane = BpxMakeHandle<BpxPlaneSurface>(origin, u, v);
    }

    BpxTpFace& face =
        m_Storage->CreateFace(plane, wire, BpxOrientation::Forward);

    return BpxOk(BpxShape(m_Graph, &face));
}

BpxResult<BpxShape> BpxMakePrimary::BuildCompound()
{
    if (m_Shapes.empty())
    {
        return BpxFail<BpxShape>(BpxStatus::InvalidInput);
    }

    for (const BpxShape& shape : m_Shapes)
    {
        if (shape.IsNull() || shape.Rep() != m_Graph.Get())
        {
            return BpxFail<BpxShape>(BpxStatus::InvalidTopology);
        }
    }

    BpxTpCompound& compound = m_Storage->CreateCompound();

    for (const BpxShape& shape : m_Shapes)
    {
        compound.AddShape(*shape.Get());
    }

    return BpxOk(BpxShape(m_Graph, &compound));
}

}  // namespace BpxNsModeling


