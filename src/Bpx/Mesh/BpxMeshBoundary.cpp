#include "BpxMeshBoundary.h"

#include "BpxCurve3d.h"
#include "BpxTpCoEdge.h"
#include "BpxTpEdge.h"
#include "BpxTpWire.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <utility>
#include <vector>

namespace bpx::mesh::detail
{
namespace
{
constexpr std::int32_t kMaxSubdivisionDepth = 12;
}  // namespace

double DistancePointToSegment(const BpxPoint3d& p,
                              const BpxPoint3d& a,
                              const BpxPoint3d& b)
{
    const BpxVector3d ab = Difference(b, a);
    const BpxVector3d ap = Difference(p, a);
    const double denominator = Dot(ab, ab);
    if (!(denominator > 0.0))
        return p.Distance2(a);

    const double t = std::max(0.0, std::min(1.0, Dot(ap, ab) / denominator));
    const BpxPoint3d projection(a.X() + t * ab.X(),
                                a.Y() + t * ab.Y(),
                                a.Z() + t * ab.Z());
    return p.Distance2(projection);
}

double ClampUnit(double x)
{
    return std::max(-1.0, std::min(1.0, x));
}

double TurnAngle(const BpxPoint3d& a,
                 const BpxPoint3d& b,
                 const BpxPoint3d& c)
{
    // 直线同向延伸时转角为 0，而不是内角 pi。
    const BpxVector3d v0 = Difference(b, a);
    const BpxVector3d v1 = Difference(c, b);
    const double l0 = v0.Length();
    const double l1 = v1.Length();
    if (!(l0 > 0.0) || !(l1 > 0.0))
        return 0.0;
    return std::acos(ClampUnit(Dot(v0, v1) / (l0 * l1)));
}

bool Subdivide(const BpxCurve3d& curve,
               double t0,
               double t1,
               const BpxPoint3d& p0,
               const BpxPoint3d& p1,
               double linear,
               double angular,
               std::int32_t depth,
               std::vector<BpxPoint3d>& output)
{
    const double tm = t0 + (t1 - t0) * 0.5;
    const double tq0 = t0 + (t1 - t0) * 0.25;
    const double tq1 = t0 + (t1 - t0) * 0.75;

    const BpxPoint3d pm = curve.Value(tm);
    const BpxPoint3d pq0 = curve.Value(tq0);
    const BpxPoint3d pq1 = curve.Value(tq1);

    const double sagitta = std::max({
        DistancePointToSegment(pm, p0, p1),
        DistancePointToSegment(pq0, p0, p1),
        DistancePointToSegment(pq1, p0, p1)});

    const double maxAngle = std::max({
        TurnAngle(p0, pq0, pm),
        TurnAngle(pq0, pm, pq1),
        TurnAngle(pm, pq1, p1)});

    const bool split = sagitta > linear || maxAngle > angular;
    if (!split)
    {
        output.push_back(p1);
        return true;
    }

    if (depth >= kMaxSubdivisionDepth)
        return false;

    if (!Subdivide(curve, t0, tm, p0, pm, linear, angular, depth + 1, output))
        return false;
    return Subdivide(curve, tm, t1, pm, p1, linear, angular, depth + 1, output);
}

bool SampleEdge(const BpxTpCoEdge& coEdge,
                double linearDeflection,
                double angularDeflection,
                std::vector<BpxPoint3d>& points)
{
    points.clear();
    const BpxTpEdge& edge = coEdge.GetEdge();
    const BpxCurve3d& curve = edge.Curve();

    // Edge 的 First/Last 对应其自身方向；CoEdge 决定在 Wire 中如何使用该 Edge。
    const bool sameSense = edge.Orientation() == coEdge.Orientation();
    const double t0 = sameSense ? edge.FirstParameter() : edge.LastParameter();
    const double t1 = sameSense ? edge.LastParameter() : edge.FirstParameter();

    if (!std::isfinite(t0) || !std::isfinite(t1) || t0 == t1)
        return false;

    const BpxPoint3d p0 = curve.Value(t0);
    const BpxPoint3d p1 = curve.Value(t1);
    points.push_back(p0);
    return Subdivide(curve, t0, t1, p0, p1,
                     linearDeflection, angularDeflection, 0, points);
}

bool SampleWire(const BpxTpWire& wire,
                double linearDeflection,
                double angularDeflection,
                std::vector<BpxPoint3d>& boundary,
                BpxMeshStatus& status)
{
    boundary.clear();
    if (!wire.IsClosed() || wire.CoEdgeCount() == 0)
    {
        status = BpxMeshStatus::OpenWire;
        return false;
    }

    for (std::size_t i = 0; i < wire.CoEdgeCount(); ++i)
    {
        std::vector<BpxPoint3d> segment;
        if (!SampleEdge(wire.GetCoEdge(i), linearDeflection,
                        angularDeflection, segment) ||
            segment.size() < 2)
        {
            status = BpxMeshStatus::OpenWire;
            return false;
        }

        if (boundary.empty())
        {
            boundary.insert(boundary.end(), segment.begin(), segment.end());
        }
        else
        {
            const double joinTolerance =
                std::max(linearDeflection * 1e-6, 1e-10);
            if (boundary.back().Distance2(segment.front()) > joinTolerance)
            {
                status = BpxMeshStatus::OpenWire;
                return false;
            }
            boundary.insert(boundary.end(), segment.begin() + 1,
                            segment.end());
        }
    }

    const double closeTolerance =
        std::max(linearDeflection * 1e-6, 1e-10);
    if (boundary.size() < 4 ||
        boundary.front().Distance2(boundary.back()) > closeTolerance)
    {
        status = BpxMeshStatus::DegenerateBoundary;
        return false;
    }
    boundary.pop_back();

    std::vector<BpxPoint3d> clean;
    clean.reserve(boundary.size());
    for (const BpxPoint3d& point : boundary)
    {
        if (clean.empty() ||
            clean.back().Distance2(point) > closeTolerance)
            clean.push_back(point);
    }
    if (clean.size() > 1 &&
        clean.front().Distance2(clean.back()) <= closeTolerance)
        clean.pop_back();
    boundary.swap(clean);
    if (boundary.size() < 3)
    {
        status = BpxMeshStatus::DegenerateBoundary;
        return false;
    }
    return true;
}

void BuildBoundaryEdges(BpxMesh& mesh)
{
    mesh.Boundary().clear();
    const std::size_t nodeCount = mesh.Nodes().size();
    if (nodeCount == 0 || mesh.Triangles().empty())
        return;

    // 无向边键：小下标在高 32 位，保证同一对节点只有唯一键。
    // 用 std::map 而不是 unordered_map，让输出顺序与插入顺序无关，
    // 同一网格重复调用得到的 Boundary() 序列完全一致。
    std::map<std::uint64_t, std::pair<std::size_t, BpxMeshEdge>> usage;

    for (const BpxMeshTriangle& triangle : mesh.Triangles())
    {
        if (triangle.A >= nodeCount || triangle.B >= nodeCount ||
            triangle.C >= nodeCount)
            continue;

        const std::uint32_t corners[3] = {triangle.A, triangle.B, triangle.C};
        for (int i = 0; i < 3; ++i)
        {
            const std::uint32_t a = corners[i];
            const std::uint32_t b = corners[(i + 1) % 3];
            if (a == b)
                continue;

            const std::uint32_t low = a < b ? a : b;
            const std::uint32_t high = a < b ? b : a;
            const std::uint64_t key =
                (static_cast<std::uint64_t>(low) << 32) |
                static_cast<std::uint64_t>(high);

            auto inserted = usage.emplace(
                key, std::make_pair(std::size_t(0), BpxMeshEdge{low, high}));
            ++inserted.first->second.first;
        }
    }

    for (const auto& item : usage)
    {
        if (item.second.first == 1)
            mesh.Boundary().push_back(item.second.second);
    }
}

bool SampleWire(const BpxTpWire& wire,
                bpx::mesh::BpxEdgeSampler& sampler,
                std::vector<BpxPoint3d>& boundary,
                BpxMeshStatus& status)
{
    boundary.clear();
    if (!wire.IsClosed() || wire.CoEdgeCount() == 0)
    {
        status = BpxMeshStatus::OpenWire;
        return false;
    }

    const double joinTolerance =
        std::max(sampler.LinearDeflection() * 1e-6, 1e-10);

    for (std::size_t i = 0; i < wire.CoEdgeCount(); ++i)
    {
        std::vector<BpxPoint3d> segment;
        if (!sampler.Sample(wire.GetCoEdge(i), segment, &status) ||
            segment.size() < 2)
        {
            if (status == BpxMeshStatus::Empty)
                status = BpxMeshStatus::OpenWire;
            return false;
        }

        if (boundary.empty())
        {
            boundary.insert(boundary.end(), segment.begin(), segment.end());
        }
        else
        {
            if (boundary.back().Distance2(segment.front()) > joinTolerance)
            {
                status = BpxMeshStatus::OpenWire;
                return false;
            }
            boundary.insert(boundary.end(), segment.begin() + 1,
                            segment.end());
        }
    }

    // 闭合线框的首末点重复，去重后交回调用方；采样器已保证端点就是拓扑顶点。
    if (boundary.size() > 1 &&
        boundary.front().Distance2(boundary.back()) <= joinTolerance)
        boundary.pop_back();

    if (boundary.size() < 3)
    {
        status = BpxMeshStatus::DegenerateBoundary;
        return false;
    }

    status = BpxMeshStatus::Ok;
    return true;
}
}  // namespace bpx::mesh::detail
