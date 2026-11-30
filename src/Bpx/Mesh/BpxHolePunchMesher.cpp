#include "BpxHolePunchMesher.h"

#include "../Math/BpxPolygon2d.h"
#include "BpxHoleCollarStitcher.h"
#include "BpxMeshDomain.h"
#include "BpxMeshPredicates.h"
#include "BpxMeshRobust.h"
#include "BpxMeshTriangulate.h"
#include "BpxSurface3d.h"
#include "BpxTpCoEdge.h"
#include "BpxTpEdge.h"
#include "BpxTpFace.h"
#include "BpxTpWire.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <set>
#include <unordered_map>
#include <vector>

namespace bpx::mesh
{
using detail::FaceData;
using detail::Point2d;
using detail::RingData;

bool BpxHolePunchMesher::PunchHolesIntoGridMesh(
    const BpxTpFace& face,
    const BpxSurface3d& surface,
    const RingData& outer,
    const std::vector<RingData>& holes,
    std::size_t triMark,
    FaceData& data) const
{
    if (holes.empty())
        return false;

    const std::size_t triCount = data.Mesh.Triangles().size();

    if (triCount <= triMark)
        return false;

    // ---- 1. 孔的参数多边形 ----
    std::vector<std::vector<BpxPoint2d>> polygons;
    std::vector<std::vector<std::uint32_t>> ringIds;

    polygons.reserve(holes.size());
    ringIds.reserve(holes.size());

    double uLo = 0.0;
    double uHi = 0.0;
    double vLo = 0.0;
    double vHi = 0.0;
    bool window = false;

    {
        const std::vector<Point2d>& outerUv = outer.StructureUV();

        for (const Point2d& point : outerUv)
        {
            if (!window)
            {
                uLo = uHi = point.x;
                vLo = vHi = point.y;
                window = true;
            }

            uLo = std::min(uLo, point.x);
            uHi = std::max(uHi, point.x);
            vLo = std::min(vLo, point.y);
            vHi = std::max(vHi, point.y);
        }
    }

    for (const RingData& hole : holes)
    {
        const std::vector<Point2d>& ringUv = hole.StructureUV();

        if (ringUv.size() < 3)
            return false;

        std::vector<BpxPoint2d> polygon;
        std::vector<std::uint32_t> ids;

        polygon.reserve(ringUv.size());
        ids.reserve(ringUv.size());

        for (const Point2d& point : ringUv)
        {
            polygon.emplace_back(point.x, point.y);
            ids.push_back(point.source);

            if (!window)
            {
                uLo = uHi = point.x;
                vLo = vHi = point.y;
                window = true;
            }

            uLo = std::min(uLo, point.x);
            uHi = std::max(uHi, point.x);
            vLo = std::min(vLo, point.y);
            vHi = std::max(vHi, point.y);
        }

        polygons.push_back(std::move(polygon));
        ringIds.push_back(std::move(ids));
    }

    if (!window || !(uHi > uLo) || !(vHi > vLo))
        return false;

    // ---- 2. 标出与孔相交的三角形 ----
    std::vector<char> removed(triCount - triMark, 0);

    const auto PointInTriangle = [](double px, double py, double ax, double ay,
                                    double bx, double by, double cx,
                                    double cy) -> bool
    {
        const double d = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);

        if (std::abs(d) < 1e-18)
            return false;

        const double l0 = ((bx - px) * (cy - py) - (by - py) * (cx - px)) / d;
        const double l1 = ((cx - px) * (ay - py) - (cy - py) * (ax - px)) / d;
        const double l2 = 1.0 - l0 - l1;

        return l0 > 1e-9 && l1 > 1e-9 && l2 > 1e-9;
    };

    std::size_t hit = 0;

    for (std::size_t t = triMark; t < triCount; ++t)
    {
        const BpxMeshTriangle& tri = data.Mesh.Triangles()[t];

        if (tri.A >= data.NodeUV.size() || tri.B >= data.NodeUV.size() ||
            tri.C >= data.NodeUV.size())
            return false;

        const Point2d& pa = data.NodeUV[tri.A];
        const Point2d& pb = data.NodeUV[tri.B];
        const Point2d& pc = data.NodeUV[tri.C];

        for (std::size_t h = 0; h < polygons.size(); ++h)
        {
            const std::vector<BpxPoint2d>& polygon = polygons[h];

            bool cut = BpxMath::PointInside(polygon, BpxPoint2d(pa.x, pa.y)) ||
                       BpxMath::PointInside(polygon, BpxPoint2d(pb.x, pb.y)) ||
                       BpxMath::PointInside(polygon, BpxPoint2d(pc.x, pc.y));

            if (!cut)
            {
                for (const BpxPoint2d& vertex : polygon)
                {
                    if (PointInTriangle(vertex.U(), vertex.V(), pa.x, pa.y,
                                        pb.x, pb.y, pc.x, pc.y))
                    {
                        cut = true;
                        break;
                    }
                }
            }

            for (std::size_t k = 0; k < polygon.size() && !cut; ++k)
            {
                const BpxPoint2d& q0 = polygon[k];
                const BpxPoint2d& q1 = polygon[(k + 1) % polygon.size()];

                cut = BpxMath::SegmentsCross(BpxPoint2d(pa.x, pa.y),
                                             BpxPoint2d(pb.x, pb.y), q0, q1) ||
                      BpxMath::SegmentsCross(BpxPoint2d(pb.x, pb.y),
                                             BpxPoint2d(pc.x, pc.y), q0, q1) ||
                      BpxMath::SegmentsCross(BpxPoint2d(pc.x, pc.y),
                                             BpxPoint2d(pa.x, pa.y), q0, q1);
            }

            if (cut)
            {
                removed[t - triMark] = 1;
                ++hit;
                break;
            }
        }
    }

    if (hit == 0)
        return false;

    // ---- 3. 被删三角形的边界有向边 → 回廊 ----
    const auto EdgeKey = [](std::uint32_t a, std::uint32_t b) -> std::uint64_t
    {
        return (static_cast<std::uint64_t>(a) << 32) |
               static_cast<std::uint64_t>(b);
    };

    std::unordered_map<std::uint64_t, int> directed;

    for (std::size_t t = triMark; t < triCount; ++t)
    {
        if (!removed[t - triMark])
            continue;

        const BpxMeshTriangle& tri = data.Mesh.Triangles()[t];

        ++directed[EdgeKey(tri.A, tri.B)];
        ++directed[EdgeKey(tri.B, tri.C)];
        ++directed[EdgeKey(tri.C, tri.A)];
    }

    std::unordered_map<std::uint32_t, std::vector<std::pair<std::uint32_t, char>>>
        outgoing;

    for (const auto& entry : directed)
    {
        if (entry.second <= 0)
            continue;

        const std::uint32_t a = static_cast<std::uint32_t>(entry.first >> 32);
        const std::uint32_t b =
            static_cast<std::uint32_t>(entry.first & 0xffffffffu);

        const auto reverse = directed.find(EdgeKey(b, a));
        const int backwards = reverse == directed.end() ? 0 : reverse->second;

        if (entry.second - backwards <= 0)
            continue;

        outgoing[a].emplace_back(b, 0);
    }

    // ---- 4. 逐圈走回廊 ----
    std::vector<std::vector<std::uint32_t>> rimLoops;

    for (auto& entry : outgoing)
    {
        std::vector<std::pair<std::uint32_t, char>>& list = entry.second;

        for (std::size_t v = 0; v < list.size(); ++v)
        {
            if (list[v].second != 0)
                continue;

            std::vector<std::uint32_t> loop;
            std::uint32_t start = entry.first;
            std::uint32_t current = start;

            loop.push_back(start);

            for (std::size_t guard = 0; guard < 4096; ++guard)
            {
                std::uint32_t next = std::numeric_limits<std::uint32_t>::max();

                const auto it = outgoing.find(current);

                if (it != outgoing.end())
                {
                    for (auto& candidate : it->second)
                    {
                        if (candidate.second == 0)
                        {
                            next = candidate.first;
                            candidate.second = 1;
                            break;
                        }
                    }
                }

                if (next == std::numeric_limits<std::uint32_t>::max())
                    break;

                if (next == start)
                    break;

                loop.push_back(next);
                current = next;
            }

            if (loop.size() >= 3)
                rimLoops.push_back(std::move(loop));
        }
    }

    if (rimLoops.empty())
        return false;

    // ---- 5. 度量尺度（u/v 一个参数单位对应多少毫米）----
    double metricU = 1.0;
    double metricV = 1.0;

    {
        const double midU = 0.5 * (uLo + uHi);
        const double midV = 0.5 * (vLo + vHi);

        double sumU = 0.0;
        double sumV = 0.0;
        int samplesU = 0;
        int samplesV = 0;

        for (int k = 0; k < 4; ++k)
        {
            const double t0 = static_cast<double>(k) / 4.0;
            const double t1 = static_cast<double>(k + 1) / 4.0;

            const BpxPoint3d p0 = surface.Value(uLo + (uHi - uLo) * t0, midV);
            const BpxPoint3d p1 = surface.Value(uLo + (uHi - uLo) * t1, midV);

            if (m_Math.IsFinite(p0) && m_Math.IsFinite(p1))
            {
                sumU += std::sqrt(p0.Distance2(p1)) / ((uHi - uLo) * 0.25);
                ++samplesU;
            }

            const BpxPoint3d q0 = surface.Value(midU, vLo + (vHi - vLo) * t0);
            const BpxPoint3d q1 = surface.Value(midU, vLo + (vHi - vLo) * t1);

            if (m_Math.IsFinite(q0) && m_Math.IsFinite(q1))
            {
                sumV += std::sqrt(q0.Distance2(q1)) / ((vHi - vLo) * 0.25);
                ++samplesV;
            }
        }

        metricU = samplesU != 0 ? sumU / samplesU : 1.0;
        metricV = samplesV != 0 ? sumV / samplesV : 1.0;
    }

    if (!(metricU > 0.0) || !(metricV > 0.0) || !std::isfinite(metricU) ||
        !std::isfinite(metricV))
    {
        metricU = 1.0;
        metricV = 1.0;
    }

    // ---- 6. 回廊 ⟷ 孔环 收口 ----
    std::vector<std::array<std::uint32_t, 3>> collar;

    for (const std::vector<std::uint32_t>& loop : rimLoops)
    {
        std::size_t best = polygons.size();
        double bestDistance = std::numeric_limits<double>::max();

        double lx = 0.0;
        double ly = 0.0;

        for (const std::uint32_t id : loop)
        {
            if (id >= data.NodeUV.size())
                return false;

            lx += data.NodeUV[id].x;
            ly += data.NodeUV[id].y;
        }

        lx /= static_cast<double>(loop.size());
        ly /= static_cast<double>(loop.size());

        for (std::size_t h = 0; h < polygons.size(); ++h)
        {
            const std::vector<BpxPoint2d>& polygon = polygons[h];

            double cx = 0.0;
            double cy = 0.0;

            for (const BpxPoint2d& vertex : polygon)
            {
                cx += vertex.U();
                cy += vertex.V();
            }

            cx /= static_cast<double>(polygon.size());
            cy /= static_cast<double>(polygon.size());

            const double distance = (lx - cx) * (lx - cx) + (ly - cy) * (ly - cy);

            if (distance < bestDistance)
            {
                bestDistance = distance;
                best = h;
            }
        }

        if (best >= polygons.size())
            return false;

        // 用"带孔区域三角化"收口：外环=回廊、内孔=孔环。按转角配对的缝合在
        // 回廊与孔环点数差一个量级时会翻面（c16 的 10 列粗格子就是），三角化
        // 不会——它按几何位置连，只跨回廊那一圈。
        std::vector<Point2d> rimPoints;
        std::vector<Point2d> holePoints;

        rimPoints.reserve(loop.size());

        for (const std::uint32_t id : loop)
        {
            if (id >= data.NodeUV.size())
                return false;

            rimPoints.push_back(Point2d{(data.NodeUV[id].x - uLo) * metricU,
                                        (data.NodeUV[id].y - vLo) * metricV, id});
        }

        const std::vector<BpxPoint2d>& polygon = polygons[best];

        holePoints.reserve(polygon.size());

        for (std::size_t k = 0; k < polygon.size(); ++k)
            holePoints.push_back(Point2d{(polygon[k].U() - uLo) * metricU,
                                         (polygon[k].V() - vLo) * metricV,
                                         ringIds[best][k]});

        const double collarScale =
            std::max(metricU * (uHi - uLo), metricV * (vHi - vLo));

        std::vector<std::uint32_t> collarIndices;
        std::vector<Point2d> collarMerged;

        if (detail::TriangulateRegion2d(rimPoints, {holePoints},
                                        detail::LengthEpsilon(collarScale),
                                        detail::AreaEpsilon(collarScale),
                                        collarIndices,
                                        &collarMerged) == BpxMeshStatus::Ok)
        {
            for (std::size_t k = 0; k + 2 < collarIndices.size(); k += 3)
            {
                const std::uint32_t a = collarMerged[collarIndices[k]].source;
                const std::uint32_t b = collarMerged[collarIndices[k + 1]].source;
                const std::uint32_t c = collarMerged[collarIndices[k + 2]].source;

                if (a == b || b == c || a == c)
                    continue;

                collar.push_back({a, b, c});
            }

            continue;
        }

        // 三角化失败再退回按转角配对
        BpxHoleCollarStitcher stitcher;
        BpxHoleCollarStitcher::Loop rimLoop;
        BpxHoleCollarStitcher::Loop holeLoop;

        rimLoop.Positions.reserve(rimPoints.size());
        rimLoop.NodeIds.reserve(rimPoints.size());

        for (const Point2d& point : rimPoints)
        {
            rimLoop.Positions.emplace_back(point.x, point.y);
            rimLoop.NodeIds.push_back(point.source);
        }

        holeLoop.Positions.reserve(holePoints.size());
        holeLoop.NodeIds.reserve(holePoints.size());

        for (const Point2d& point : holePoints)
        {
            holeLoop.Positions.emplace_back(point.x, point.y);
            holeLoop.NodeIds.push_back(point.source);
        }

        std::vector<std::array<std::uint32_t, 3>> part;

        if (!stitcher.Stitch(rimLoop, holeLoop, part) || part.empty())
        {

            return false;
        }

        collar.insert(collar.end(), part.begin(), part.end());

    }

    // ---- 7. 删掉被挖的三角形，补上收口 ----
    {
        std::vector<BpxMeshTriangle> kept;
        kept.reserve(triCount);

        for (std::size_t t = triMark; t < triCount; ++t)
        {
            if (!removed[t - triMark])
                kept.push_back(data.Mesh.Triangles()[t]);
        }

        data.Mesh.Triangles().resize(triMark);

        for (const BpxMeshTriangle& triangle : kept)
            data.Mesh.Triangles().push_back(triangle);
    }

    for (const std::array<std::uint32_t, 3>& triangle : collar)
    {
        if (triangle[0] == triangle[1] || triangle[1] == triangle[2] ||
            triangle[0] == triangle[2])
            continue;

        BpxVector3d reference(0.0, 0.0, 0.0);

        for (const std::uint32_t id : triangle)
        {
            if (id >= data.NodeUV.size())
                return false;

            const BpxVector3d local = m_Math.NormalizedOrZero(
                face.Normal(data.NodeUV[id].x, data.NodeUV[id].y));

            reference = BpxVector3d(reference.X() + local.X(),
                                    reference.Y() + local.Y(),
                                    reference.Z() + local.Z());
        }

        reference = m_Math.NormalizedOrZero(reference);

        if (m_Math.Dot(reference, reference) <= 0.0)
            continue;

        m_TopologyOps.AppendTriangle(data.Mesh, triangle[0], triangle[1], triangle[2], reference);
    }

    return true;
}
}  // namespace bpx::mesh
