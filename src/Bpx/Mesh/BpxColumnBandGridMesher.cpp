#include "BpxColumnBandGridMesher.h"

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

bool BpxColumnBandGridMesher::ColumnBandGridAttempt(
    const BpxTpFace& face,
    const BpxSurface3d& surface,
    const RingData& outer,
    const std::vector<RingData>& holes,
    bool swap,
    std::size_t nodeMark,
    std::size_t triMark,
    std::size_t uvMark,
    FaceData& data,
    const BpxFaceMeshOptions& options,
    BpxMeshStatus& status) const
{
    const auto Reject = [&](const char* why) -> bool
    {
        (void)why;
        return false;
    };

    const auto RollbackIt = [&]() -> bool
    {
        data.Mesh.Nodes().resize(nodeMark);
        data.Mesh.Triangles().resize(triMark);
        data.NodeUV.resize(uvMark);
        return false;
    };

    const std::vector<Point2d>& ring = outer.StructureUV();

    if (ring.size() < 8 || outer.UV.size() != ring.size() ||
        outer.Positions.size() != ring.size())
        return Reject("环节点数");

    // 列坐标 c / 行坐标 r（swap 决定 c 取 u 还是 v）
    const auto Col = [&](const Point2d& point) { return swap ? point.y : point.x; };
    const auto Row = [&](const Point2d& point) { return swap ? point.x : point.y; };

    const auto Eval = [&](double c, double r) -> BpxPoint3d
    {
        return swap ? surface.Value(r, c) : surface.Value(c, r);
    };

    const auto MakeUV = [&](double c, double r)
    {
        return Point2d{swap ? r : c, swap ? c : r, 0};
    };

    double cLo = Col(ring.front());
    double cHi = cLo;
    double rLo = Row(ring.front());
    double rHi = rLo;

    for (const Point2d& point : ring)
    {
        cLo = std::min(cLo, Col(point));
        cHi = std::max(cHi, Col(point));
        rLo = std::min(rLo, Row(point));
        rHi = std::max(rHi, Row(point));
    }

    const double cSpan = cHi - cLo;
    const double rSpan = rHi - rLo;

    if (!(cSpan > 1e-9) || !(rSpan > 1e-9))
        return Reject("跨度");

    // ---- 1. 列位置：环上"沿列方向走"的边的断点 ----
    std::vector<double> breakpoints;

    for (std::size_t i = 0; i < ring.size(); ++i)
    {
        const Point2d& a = ring[i];
        const Point2d& b = ring[(i + 1) % ring.size()];

        if (std::abs(Col(b) - Col(a)) >= std::abs(Row(b) - Row(a)))
        {
            breakpoints.push_back(Col(a));
            breakpoints.push_back(Col(b));
        }
    }

    if (breakpoints.size() < 6)
        return Reject("断点太少");

    std::sort(breakpoints.begin(), breakpoints.end());

    const double tolC = 1e-6 * cSpan;

    std::vector<double> columns;

    for (const double c : breakpoints)
    {
        if (columns.empty() || c - columns.back() > tolC)
            columns.push_back(c);
    }

    if (columns.size() < 4 || columns.size() > 129)
        return Reject("列数");

    // ---- 2. 每列的区间（截线与环的交点）----
    const double nudge = 1e-7 * cSpan;

    std::vector<double> columnMin(columns.size(), 0.0);
    std::vector<double> columnMax(columns.size(), 0.0);

    for (std::size_t k = 0; k < columns.size(); ++k)
    {
        double c = columns[k];

        // 列值来自环节点的参数，截线正好穿过顶点：一律往里挪一点，
        // 否则"严格穿过两边"的判定拿不到交点。
        c += (k + 1 == columns.size()) ? -nudge : nudge;

        double lo = std::numeric_limits<double>::max();
        double hi = -std::numeric_limits<double>::max();
        std::size_t hits = 0;

        for (std::size_t i = 0; i < ring.size(); ++i)
        {
            const Point2d& a = ring[i];
            const Point2d& b = ring[(i + 1) % ring.size()];

            const double ca = Col(a);
            const double cb = Col(b);

            if ((ca - c) * (cb - c) < 0.0)
            {
                const double t = (c - ca) / (cb - ca);
                const double r = Row(a) + t * (Row(b) - Row(a));

                lo = std::min(lo, r);
                hi = std::max(hi, r);
                ++hits;
            }
        }

        if (hits < 2 || !(hi > lo))
            return Reject("截线交点不足");

        columnMin[k] = lo;
        columnMax[k] = hi;
    }

    // ---- 3. 度量尺度 ----
    double metricC = 1.0;
    double metricR = 1.0;

    {
        const double midC = 0.5 * (cLo + cHi);
        const double midR = 0.5 * (rLo + rHi);

        double sumC = 0.0;
        double sumR = 0.0;
        int samplesC = 0;
        int samplesR = 0;

        for (int k = 0; k < 4; ++k)
        {
            const double t0 = static_cast<double>(k) / 4.0;
            const double t1 = static_cast<double>(k + 1) / 4.0;

            const BpxPoint3d p0 = Eval(cLo + cSpan * t0, midR);
            const BpxPoint3d p1 = Eval(cLo + cSpan * t1, midR);

            if (m_Math.IsFinite(p0) && m_Math.IsFinite(p1))
            {
                sumC += std::sqrt(p0.Distance2(p1)) / (cSpan * 0.25);
                ++samplesC;
            }

            const BpxPoint3d q0 = Eval(midC, rLo + rSpan * t0);
            const BpxPoint3d q1 = Eval(midC, rLo + rSpan * t1);

            if (m_Math.IsFinite(q0) && m_Math.IsFinite(q1))
            {
                sumR += std::sqrt(q0.Distance2(q1)) / (rSpan * 0.25);
                ++samplesR;
            }
        }

        metricC = samplesC != 0 ? sumC / samplesC : 1.0;
        metricR = samplesR != 0 ? sumR / samplesR : 1.0;
    }

    if (!(metricC > 0.0) || !(metricR > 0.0) || !std::isfinite(metricC) ||
        !std::isfinite(metricR))
    {
        metricC = 1.0;
        metricR = 1.0;
    }

    // ---- 4. 行数：按长宽比，不按边界点数 ----
    const double cellWidth =
        metricC * cSpan / static_cast<double>(columns.size() - 1);

    const double aspect = options.ColumnGridAspect;

    std::size_t rows = static_cast<std::size_t>(
        std::ceil(metricR * rSpan / (cellWidth * aspect)));

    rows = std::max<std::size_t>(rows, 1);
    rows = std::min<std::size_t>(rows, 64);

    // ---- 5. 节点 ----
    const std::size_t nc = columns.size();
    const std::size_t nr = rows + 1;

    std::vector<std::uint32_t> ids(
        nc * nr, std::numeric_limits<std::uint32_t>::max());

    // 环上 (c,r) 的对应点：优先复用原节点；否则落在环的弦上（与邻面弦线
    // 严格共线，只差 T 形节点，不会出现可见缝隙）。
    const auto RingPoint = [&](double c, double r, BpxPoint3d& out,
                               std::uint32_t& existing) -> bool
    {
        existing = std::numeric_limits<std::uint32_t>::max();

        for (const Point2d& point : ring)
        {
            if (std::abs(Col(point) - c) <= 1e-9 * cSpan &&
                std::abs(Row(point) - r) <= 1e-6 * rSpan)
            {
                existing = point.source;
                return true;
            }
        }

        for (std::size_t i = 0; i < ring.size(); ++i)
        {
            const Point2d& a = ring[i];
            const Point2d& b = ring[(i + 1) % ring.size()];

            const double ca = Col(a);
            const double cb = Col(b);

            if (std::abs(cb - ca) <= 1e-12)
                continue;

            const double t = (c - ca) / (cb - ca);

            if (t < -1e-6 || t > 1.0 + 1e-6)
                continue;

            const double edgeRow = Row(a) + t * (Row(b) - Row(a));

            if (std::abs(edgeRow - r) > 1e-6 * rSpan)
                continue;

            const BpxPoint3d& pa = data.Mesh.Nodes()[a.source].Point();
            const BpxPoint3d& pb = data.Mesh.Nodes()[b.source].Point();
            const double tt = std::max(0.0, std::min(1.0, t));

            out = BpxPoint3d(pa.X() + tt * (pb.X() - pa.X()),
                             pa.Y() + tt * (pb.Y() - pa.Y()),
                             pa.Z() + tt * (pb.Z() - pa.Z()));
            return true;
        }

        return false;
    };

    for (std::size_t k = 0; k < nc; ++k)
    {
        for (std::size_t j = 0; j < nr; ++j)
        {
            const double t =
                static_cast<double>(j) / static_cast<double>(rows);
            const double c = columns[k];
            const double r = columnMin[k] + t * (columnMax[k] - columnMin[k]);

            std::uint32_t& id = ids[j * nc + k];

            if (j == 0 || j == rows)
            {
                BpxPoint3d position(0.0, 0.0, 0.0);
                std::uint32_t existing =
                    std::numeric_limits<std::uint32_t>::max();

                if (!RingPoint(c, r, position, existing))
                    return Reject("边界点不在环上");

                if (existing != std::numeric_limits<std::uint32_t>::max())
                {
                    id = existing;
                    continue;
                }

                if (!m_Math.IsFinite(position))
                    return RollbackIt();

                Point2d uv = MakeUV(c, r);

                id = static_cast<std::uint32_t>(data.Mesh.Nodes().size());
                data.Mesh.Nodes().push_back(BpxMeshNode(position));
                uv.source = id;
                data.NodeUV.push_back(uv);
                continue;
            }

            const BpxPoint3d position = Eval(c, r);

            if (!m_Math.IsFinite(position))
                return RollbackIt();

            Point2d uv = MakeUV(c, r);

            id = static_cast<std::uint32_t>(data.Mesh.Nodes().size());
            data.Mesh.Nodes().push_back(BpxMeshNode(position));
            uv.source = id;
            data.NodeUV.push_back(uv);
        }
    }

    // ---- 6. 单元 ----
    const BpxVector3d reference = m_Math.NormalizedOrZero(
        face.Normal(swap ? 0.5 * (rLo + rHi) : 0.5 * (cLo + cHi),
                    swap ? 0.5 * (cLo + cHi) : 0.5 * (rLo + rHi)));

    for (std::size_t j = 0; j < rows; ++j)
    {
        for (std::size_t k = 0; k + 1 < nc; ++k)
        {
            const std::uint32_t a = ids[j * nc + k];
            const std::uint32_t b = ids[j * nc + k + 1];
            const std::uint32_t cc = ids[(j + 1) * nc + k + 1];
            const std::uint32_t d = ids[(j + 1) * nc + k];

            if (a == std::numeric_limits<std::uint32_t>::max() ||
                b == std::numeric_limits<std::uint32_t>::max() ||
                cc == std::numeric_limits<std::uint32_t>::max() ||
                d == std::numeric_limits<std::uint32_t>::max())
            {
                return RollbackIt();
            }

            m_TopologyOps.AppendTriangle(data.Mesh, a, b, cc, reference);
            m_TopologyOps.AppendTriangle(data.Mesh, a, cc, d, reference);
        }
    }

    if (data.Mesh.Triangles().size() == triMark)
        return RollbackIt();

    if (!m_HolePunchMesher.PunchHolesIntoGridMesh(face, surface, outer, holes, triMark, data))
        return Reject("挖孔失败");

    status = BpxMeshStatus::Ok;
    return true;
}

bool BpxColumnBandGridMesher::BuildColumnBandGridMesh(
    const BpxTpFace& face,
    const BpxSurface3d& surface,
    const RingData& outer,
    const std::vector<RingData>& holes,
    FaceData& data,
    const BpxFaceMeshOptions& options,
    BpxMeshStatus& status) const
{
    if (holes.empty())
        return false;

    const std::size_t nodeMark = data.Mesh.Nodes().size();
    const std::size_t triMark = data.Mesh.Triangles().size();
    const std::size_t uvMark = data.NodeUV.size();

    for (int attempt = 0; attempt < 2; ++attempt)
    {
        if (ColumnBandGridAttempt(face, surface, outer, holes, attempt == 1,
                                  nodeMark, triMark, uvMark, data, options,
                                  status))
            return true;

        data.Mesh.Nodes().resize(nodeMark);
        data.Mesh.Triangles().resize(triMark);
        data.NodeUV.resize(uvMark);
    }

    return false;
}
}  // namespace bpx::mesh
