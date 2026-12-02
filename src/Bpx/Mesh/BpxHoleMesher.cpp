#include "BpxHoleMesher.h"

#include "../Math/BpxPolygon2d.h"
#include "BpxMeshDomain.h"
#include "BpxMeshRobust.h"
#include "BpxTriangulationOps.h"
#include "BpxSurface3d.h"
#include "BpxTpCoEdge.h"
#include "BpxTpEdge.h"
#include "BpxTpFace.h"
#include "BpxTpWire.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>
#include "BpxNs.h"

namespace BpxNsMesh
{

using BpxNsMeshDetail::FaceData;
using BpxNsMeshDetail::Point2d;
using BpxNsMeshDetail::RingData;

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

            bool cut = BpxNsMath::PointInside(polygon, BpxPoint2d(pa.x, pa.y)) ||
                       BpxNsMath::PointInside(polygon, BpxPoint2d(pb.x, pb.y)) ||
                       BpxNsMath::PointInside(polygon, BpxPoint2d(pc.x, pc.y));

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

                cut = BpxNsMath::SegmentsCross(BpxPoint2d(pa.x, pa.y),
                                             BpxPoint2d(pb.x, pb.y), q0, q1) ||
                      BpxNsMath::SegmentsCross(BpxPoint2d(pb.x, pb.y),
                                             BpxPoint2d(pc.x, pc.y), q0, q1) ||
                      BpxNsMath::SegmentsCross(BpxPoint2d(pc.x, pc.y),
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

        if (BpxNsMeshDetail::TriangulateRegion2d(rimPoints, {holePoints},
                                        BpxNsMeshDetail::LengthEpsilon(collarScale),
                                        BpxNsMeshDetail::AreaEpsilon(collarScale),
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

namespace
{
/// 三角形有向面积（逆时针为正）
double TriangleArea(const BpxPoint2d& a, const BpxPoint2d& b, const BpxPoint2d& c)
{
    return 0.5 * ((b.U() - a.U()) * (c.V() - a.V()) -
                  (c.U() - a.U()) * (b.V() - a.V()));
}

/// 把角度折算到 [0, 2π)
double WrapAngle(double angle)
{
    constexpr double kTwoPi = 6.283185307179586;

    while (angle < 0.0)
    {
        angle += kTwoPi;
    }

    while (angle >= kTwoPi)
    {
        angle -= kTwoPi;
    }

    return angle;
}

/**
 * @brief 按"绕孔心转过的角度"给环参数化
 *
 * 孔周环带是绕孔心的一个环，用转角做参数比周长参数稳：斜孔（窗口斜面）沿
 * 周长的方向与阶梯环的方向会漂移，按周长配对会在漂移处翻出负面积三角形；
 * 按转角配对则始终是"沿同一条射线由外向内"，不会翻。
 *
 * @param refAngle 全局参考射线角。两条环必须用同一个参考角，否则起点错位，
 *                 会出现"顶栏顶点配到孔底顶点"这种跨半个窗口的错误配对。
 * @return 长度 n+1 的单调数组，末项 1.0；环退化（转角总量为 0）全 0
 */
std::vector<double> AngularParams(const std::vector<BpxPoint2d>& loop,
                                  double centerU,
                                  double centerV,
                                  double refAngle)
{
    const std::size_t count = loop.size();
    std::vector<double> params(count + 1, 0.0);

    if (count == 0)
    {
        return params;
    }

    double accumulated = 0.0;
    double previous = 0.0;

    for (std::size_t i = 0; i < count; ++i)
    {
        const double absolute =
            std::atan2(loop[i].V() - centerV, loop[i].U() - centerU);

        if (i == 0)
        {
            accumulated = WrapAngle(absolute - refAngle);
        }
        else
        {
            accumulated += WrapAngle(absolute - previous);
        }

        previous = absolute;
        params[i] = accumulated;
    }

    // 补上"末点回到首点"的那一段转角，再归一化到 [0, 1]
    const double total = accumulated + WrapAngle(refAngle - previous);

    if (!(total > 0.0))
    {
        return std::vector<double>(count + 1, 0.0);
    }

    for (std::size_t i = 0; i < count; ++i)
    {
        params[i] /= total;
    }

    params[count] = 1.0;
    return params;
}

/// 把环旋转到"首点最接近参考射线"的位置，两条环才从同一条射线开始配对
void RotateToReference(std::vector<BpxPoint2d>& loop,
                       std::vector<std::uint32_t>& ids,
                       double centerU,
                       double centerV,
                       double refAngle)
{
    const std::size_t count = loop.size();

    if (count < 2)
    {
        return;
    }

    std::size_t best = 0;
    double bestGap = 0.0;

    for (std::size_t i = 0; i < count; ++i)
    {
        const double gap = WrapAngle(std::atan2(loop[i].V() - centerV,
                                                loop[i].U() - centerU) - refAngle);

        if (i == 0 || gap < bestGap)
        {
            best = i;
            bestGap = gap;
        }
    }

    if (best == 0)
    {
        return;
    }

    std::rotate(loop.begin(), loop.begin() + static_cast<std::ptrdiff_t>(best), loop.end());
    std::rotate(ids.begin(), ids.begin() + static_cast<std::ptrdiff_t>(best), ids.end());
}

/**
 * @brief 按归一化周长给环参数化
 *
 * 两种口径的分工：孔周环带用转角（孔可能斜、可能贴边，周长方向会漂），
 * 外框与内缩网格边界用周长（带面往往又宽又扁，转角会被径向压扁）。
 */
std::vector<double> PerimeterParams(const std::vector<BpxPoint2d>& loop)
{
    const std::size_t count = loop.size();
    std::vector<double> params(count + 1, 0.0);

    if (count == 0)
    {
        return params;
    }

    double total = 0.0;

    for (std::size_t i = 0; i < count; ++i)
    {
        const BpxPoint2d& a = loop[i];
        const BpxPoint2d& b = loop[(i + 1) % count];

        const double du = b.U() - a.U();
        const double dv = b.V() - a.V();

        total += std::sqrt(du * du + dv * dv);
    }

    if (!(total > 0.0))
    {
        return std::vector<double>(count + 1, 0.0);
    }

    double accumulated = 0.0;

    for (std::size_t i = 1; i < count; ++i)
    {
        const BpxPoint2d& a = loop[i - 1];
        const BpxPoint2d& b = loop[i];

        const double du = b.U() - a.U();
        const double dv = b.V() - a.V();

        accumulated += std::sqrt(du * du + dv * dv);
        params[i] = accumulated / total;
    }

    params[count] = 1.0;
    return params;
}

/// 把环旋转到"离目标点最近的顶点"成为首点：周长口径下两条环得从同一边起算
void RotateToNearest(std::vector<BpxPoint2d>& loop,
                     std::vector<std::uint32_t>& ids,
                     const BpxPoint2d& target)
{
    const std::size_t count = loop.size();

    if (count < 2)
    {
        return;
    }

    std::size_t best = 0;
    double bestDistance = 0.0;

    for (std::size_t i = 0; i < count; ++i)
    {
        const double du = loop[i].U() - target.U();
        const double dv = loop[i].V() - target.V();
        const double distance = du * du + dv * dv;

        if (i == 0 || distance < bestDistance)
        {
            best = i;
            bestDistance = distance;
        }
    }

    if (best == 0)
    {
        return;
    }

    std::rotate(loop.begin(), loop.begin() + static_cast<std::ptrdiff_t>(best), loop.end());
    std::rotate(ids.begin(), ids.begin() + static_cast<std::ptrdiff_t>(best), ids.end());
}
}  // namespace

bool BpxHoleCollarStitcher::Stitch(
    const Loop& outer,
    const Loop& inner,
    std::vector<std::array<std::uint32_t, 3>>& triangles,
    Mode mode)
{
    m_Error.clear();
    triangles.clear();

    const std::size_t outerCount = outer.Size();
    const std::size_t innerCount = inner.Size();

    if (outerCount < 3 || innerCount < 3 || outer.Positions.size() != outerCount ||
        inner.Positions.size() != innerCount)
    {
        m_Error = "loop too small";
        return false;
    }

    // 两条环统一成逆时针，缝合规则才与三角形绕序一致
    std::vector<BpxPoint2d> outerPositions = outer.Positions;
    std::vector<BpxPoint2d> innerPositions = inner.Positions;
    std::vector<std::uint32_t> outerIds = outer.NodeIds;
    std::vector<std::uint32_t> innerIds = inner.NodeIds;

    if (!BpxNsMath::IsCounterClockwise(outerPositions))
    {
        BpxNsMath::ReverseLoop(outerPositions);
        std::reverse(outerIds.begin(), outerIds.end());
    }

    if (!BpxNsMath::IsCounterClockwise(innerPositions))
    {
        BpxNsMath::ReverseLoop(innerPositions);
        std::reverse(innerIds.begin(), innerIds.end());
    }

    std::vector<double> outerParam;
    std::vector<double> innerParam;

    if (mode == Mode::Perimeter)
    {
        // 周长口径：两条环从"外环首点附近"同一边起算，沿周长均匀推进
        RotateToNearest(innerPositions, innerIds, outerPositions[0]);

        outerParam = PerimeterParams(outerPositions);
        innerParam = PerimeterParams(innerPositions);
    }
    else
    {
        // 孔心 = 内环顶点平均值
        double centerU = 0.0;
        double centerV = 0.0;

        for (const BpxPoint2d& point : innerPositions)
        {
            centerU += point.U();
            centerV += point.V();
        }

        centerU /= static_cast<double>(innerCount);
        centerV /= static_cast<double>(innerCount);

        // 全局参考射线：内环首点方向。外环旋转到该方向，两条环从同一条射线起步
        const double refAngle =
            std::atan2(innerPositions[0].V() - centerV,
                       innerPositions[0].U() - centerU);

        RotateToReference(outerPositions, outerIds, centerU, centerV, refAngle);

        outerParam = AngularParams(outerPositions, centerU, centerV, refAngle);
        innerParam = AngularParams(innerPositions, centerU, centerV, refAngle);
    }

    if (outerParam.size() != outerCount + 1 || innerParam.size() != innerCount + 1)
    {
        m_Error = "param size mismatch";
        return false;
    }

    // 两环的配对参数必须都是从同一方向起算的单调序列，否则配对无意义
    for (std::size_t i = 1; i < outerCount; ++i)
    {
        if (outerParam[i] < outerParam[i - 1])
        {
            m_Error = "outer loop param not monotonic";
            return false;
        }
    }

    for (std::size_t i = 1; i < innerCount; ++i)
    {
        if (innerParam[i] < innerParam[i - 1])
        {
            m_Error = "inner loop param not monotonic";
            return false;
        }
    }

    triangles.reserve(outerCount + innerCount);

    std::size_t a = 0;
    std::size_t b = 0;
    std::size_t guard = 0;

    while (a < outerCount || b < innerCount)
    {
        if (++guard > outerCount + innerCount + 8)
        {
            m_Error = "stitch did not terminate";
            triangles.clear();
            return false;
        }

        const double nextOuter = (a < outerCount) ? outerParam[a + 1] : 1.0;
        const double nextInner = (b < innerCount) ? innerParam[b + 1] : 1.0;

        // 两个候选：推进外环发 (o0,o1,h)，推进内环发 (o,h1,h0)。
        // 优先取"形状可用（面积为正）"的那个；都能用时按转角增量小的推进，
        // 保证缝合宽度沿周长均匀。真实数据里孔会贴到某一行格线上，环带局部
        // 厚度趋零，光看转角会翻出负面积三角形，所以面积是硬条件。
        const std::size_t o0 = a % outerCount;
        const std::size_t o1 = (a + 1) % outerCount;
        const std::size_t h0 = b % innerCount;
        const std::size_t h1 = (b + 1) % innerCount;

        const double areaOuter = TriangleArea(outerPositions[o0], outerPositions[o1],
                                              innerPositions[h0]);
        const double areaInner = TriangleArea(outerPositions[o0], innerPositions[h1],
                                              innerPositions[h0]);

        bool advanceOuter = false;

        if (a >= outerCount)
        {
            advanceOuter = false;
        }
        else if (b >= innerCount)
        {
            advanceOuter = true;
        }
        else if (areaOuter > 0.0 && areaInner <= 0.0)
        {
            advanceOuter = true;
        }
        else if (areaInner > 0.0 && areaOuter <= 0.0)
        {
            advanceOuter = false;
        }
        else if (areaOuter <= 0.0 && areaInner <= 0.0)
        {
            advanceOuter = areaOuter >= areaInner;
        }
        else
        {
            advanceOuter = nextOuter <= nextInner;
        }

        if (advanceOuter)
        {
            const std::size_t o0 = a % outerCount;
            const std::size_t o1 = (a + 1) % outerCount;
            const std::size_t h = b % innerCount;

            if (outerIds[o0] != outerIds[o1] && outerIds[o0] != innerIds[h] &&
                outerIds[o1] != innerIds[h])
            {
                triangles.push_back({outerIds[o0], outerIds[o1], innerIds[h]});
            }

            ++a;
        }
        else
        {
            const std::size_t o = a % outerCount;
            const std::size_t h0 = b % innerCount;
            const std::size_t h1 = (b + 1) % innerCount;

            if (innerIds[h0] != innerIds[h1] && outerIds[o] != innerIds[h0] &&
                outerIds[o] != innerIds[h1])
            {
                triangles.push_back({outerIds[o], innerIds[h1], innerIds[h0]});
            }

            ++b;
        }
    }

    if (triangles.size() < 3)
    {
        m_Error = "no triangle emitted";
        triangles.clear();
        return false;
    }

    std::unordered_map<std::uint32_t, BpxPoint2d> positions;
    positions.reserve(outerCount + innerCount);

    for (std::size_t i = 0; i < outerCount; ++i)
    {
        positions.emplace(outerIds[i], outerPositions[i]);
    }

    for (std::size_t i = 0; i < innerCount; ++i)
    {
        positions.emplace(innerIds[i], innerPositions[i]);
    }

    const double expectedArea = std::fabs(BpxNsMath::SignedArea(outerPositions)) -
                                std::fabs(BpxNsMath::SignedArea(innerPositions));

    if (!Validate(positions, expectedArea, triangles))
    {
        triangles.clear();
        return false;
    }

    return true;
}

bool BpxHoleCollarStitcher::Validate(
    const std::unordered_map<std::uint32_t, BpxPoint2d>& positions,
    double expectedArea,
    const std::vector<std::array<std::uint32_t, 3>>& triangles)
{
    if (!(expectedArea > 0.0))
    {
        m_Error = "inner loop larger than outer";
        return false;
    }

    double totalArea = 0.0;

    for (const std::array<std::uint32_t, 3>& triangle : triangles)
    {
        const auto it0 = positions.find(triangle[0]);
        const auto it1 = positions.find(triangle[1]);
        const auto it2 = positions.find(triangle[2]);

        if (it0 == positions.end() || it1 == positions.end() || it2 == positions.end())
        {
            m_Error = "triangle refers to unknown node";
            return false;
        }

        const double area = TriangleArea(it0->second, it1->second, it2->second);

        // 环带局部厚度趋零时会出微小的负面积三角形，按环带面积的量级给一点噪声余量
        if (area < -1e-6 * expectedArea)
        {
            char text[192];
            std::snprintf(text, sizeof(text),
                          "inverted tri area=%.3g a=(%.3f,%.3f) b=(%.3f,%.3f) "
                          "c=(%.3f,%.3f)",
                          area, it0->second.U(), it0->second.V(),
                          it1->second.U(), it1->second.V(),
                          it2->second.U(), it2->second.V());
            m_Error = text;
            return false;
        }

        totalArea += area;
    }

    const double tolerance = 0.02 * expectedArea;

    if (std::fabs(totalArea - expectedArea) > tolerance)
    {
        char text[128];
        std::snprintf(text, sizeof(text), "stitched area %.4g != collar %.4g",
                      totalArea, expectedArea);
        m_Error = text;
        return false;
    }

    return true;
}
}  // namespace BpxNsMesh

