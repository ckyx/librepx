#include "BpxRuledMesher.h"

#include "BpxMeshDomain.h"
#include "BpxMeshRobust.h"
#include "BpxSurface3d.h"
#include "BpxTpFace.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <utility>
#include <vector>

namespace bpx::mesh
{
using detail::FaceData;
using detail::Point2d;
using detail::RingData;

bool BpxRuledMesher::Fail(const char* reason) const
{
    (void)reason;

    return false;
}

bool BpxRuledMesher::Fail(const char* reason, BpxMeshStatus& status) const
{
    (void)reason;

    status = BpxMeshStatus::TriangulationFailed;
    return false;
}

bool BpxRuledMesher::Rollback(FaceData& data,
                              std::size_t nodeMark,
                              std::size_t triMark,
                              std::size_t uvMark,
                              BpxMeshStatus& status) const
{
    data.Mesh.Nodes().resize(nodeMark);
    data.Mesh.Triangles().resize(triMark);
    data.NodeUV.resize(uvMark);
    data.Mesh.Normals().resize(nodeMark);
    status = BpxMeshStatus::TriangulationFailed;
    return false;
}

bool BpxRuledMesher::FindNode(const std::vector<Point2d>& native,
                              const FaceData& data,
                              double u,
                              double v,
                              double lengthEps,
                              std::uint32_t& id) const
{
    for (std::size_t i = 0; i < native.size(); ++i)
    {
        if (std::abs(native[i].x - u) <= lengthEps &&
            std::abs(native[i].y - v) <= lengthEps)
        {
            id = native[i].source;
            return id < data.Mesh.Nodes().size();
        }
    }

    return false;
}

bool BpxRuledMesher::CollectStripRows(
    const std::vector<Point2d>& native,
    const FaceData& data,
    bool straightU,
    double lengthEps,
    const std::vector<double>& us,
    const std::vector<double>& vs,
    std::vector<StripRow>& rows) const
{
    if (!straightU)
    {
        // v 是直线方向：只保留 vMin / vMax 两条边，沿 u 连接。
        const double vFirst = vs.front();
        const double vLast = vs.back();
        std::vector<double> columns;

        for (const Point2d& point : native)
        {
            if (std::abs(point.y - vFirst) <= lengthEps ||
                std::abs(point.y - vLast) <= lengthEps)
            {
                columns.push_back(point.x);
            }
        }

        std::sort(columns.begin(), columns.end());
        columns.erase(std::unique(columns.begin(), columns.end(),
                                  [&](double a, double b)
                                  {
                                      return std::abs(a - b) <= lengthEps;
                                  }),
                      columns.end());

        for (double u : columns)
        {
            StripRow row;
            row.parameter = u;

            if (!FindNode(native, data, u, vFirst, lengthEps, row.first) ||
                !FindNode(native, data, u, vLast, lengthEps, row.second))
            {
                return false;
            }

            rows.push_back(row);
        }
    }
    else
    {
        // u 是直线方向：只保留 uMin / uMax 两条边，沿 v 连接。
        const double uFirst = us.front();
        const double uLast = us.back();
        std::vector<double> columns;

        for (const Point2d& point : native)
        {
            if (std::abs(point.x - uFirst) <= lengthEps ||
                std::abs(point.x - uLast) <= lengthEps)
            {
                columns.push_back(point.y);
            }
        }

        std::sort(columns.begin(), columns.end());
        columns.erase(std::unique(columns.begin(), columns.end(),
                                  [&](double a, double b)
                                  {
                                      return std::abs(a - b) <= lengthEps;
                                  }),
                      columns.end());

        for (double v : columns)
        {
            StripRow row;
            row.parameter = v;

            if (!FindNode(native, data, uFirst, v, lengthEps, row.first) ||
                !FindNode(native, data, uLast, v, lengthEps, row.second))
            {
                return false;
            }

            rows.push_back(row);
        }
    }

    return true;
}

bool BpxRuledMesher::BuildRuledStrip(const BpxTpFace& face,
                                     const BpxSurface3d& surface,
                                     RingData& outer,
                                     FaceData& data,
                                     bool straightU,
                                     double lengthEps) const
{
    const std::vector<Point2d>& native = outer.StructureUV();

    if (native.size() < 4 || outer.Positions.size() != native.size())
        return Fail("ring-size");

    std::vector<double> us;
    std::vector<double> vs;

    if (!detail::IsAxisAlignedRectangle(native, lengthEps, us, vs) ||
        us.size() < 2 || vs.size() < 2)
    {
        return Fail("not-axis-rectangle");
    }

    std::vector<StripRow> rows;

    if (!CollectStripRows(native, data, straightU, lengthEps, us, vs, rows))
    {
        return Fail(straightU ? "missing-opposite-rim-node-u"
                              : "missing-opposite-rim-node-v");
    }

    if (rows.size() < 2)
        return Fail("too-few-strip-rows");

    const bool periodic = straightU ? surface.IsPeriodicV()
                                    : surface.IsPeriodicU();
    double period = 0.0;

    if (periodic)
    {
        double uMin = 0.0;
        double uMax = 0.0;
        double vMin = 0.0;
        double vMax = 0.0;
        surface.ParameterDomain(uMin, uMax, vMin, vMax);
        period = straightU ? (vMax - vMin) : (uMax - uMin);
    }

    bool closed = false;

    if (periodic && period > 0.0 && rows.size() >= 3)
    {
        const double gap = rows.back().parameter - rows.front().parameter;
        const double weld =
            std::max(detail::kFaceMeshPointWeld, lengthEps * 10.0);

        if (std::abs(gap - period) <=
            std::max(lengthEps * 10.0, period * 1e-6))
        {
            const BpxPoint3d& first1 =
                data.Mesh.Nodes()[rows.front().first].Point();
            const BpxPoint3d& first2 =
                data.Mesh.Nodes()[rows.back().first].Point();
            const BpxPoint3d& second1 =
                data.Mesh.Nodes()[rows.front().second].Point();
            const BpxPoint3d& second2 =
                data.Mesh.Nodes()[rows.back().second].Point();

            if (m_Math.Distance2(first1, first2) <= weld &&
                m_Math.Distance2(second1, second2) <= weld)
            {
                rows.pop_back();
                closed = true;
            }
        }
    }

    if (rows.size() < 2)
        return Fail("too-few-strip-rows");

    const double low = straightU ? us.front() : vs.front();
    const double high = straightU ? us.back() : vs.back();
    const double centerOther = 0.5 * (low + high);

    // 直向站：从（可能已被壳级密度匹配细化过的）直边取另一方向坐标。直边只
    // 落在两条边界上（straightU=false 时 u=uMin/uMax），取直方向坐标即得各站。
    std::vector<double> stations;
    {
        const double edgeParamFirst = straightU ? vs.front() : us.front();
        const double edgeParamLast = straightU ? vs.back() : us.back();

        for (const Point2d& point : native)
        {
            const double onEdge = straightU ? point.y : point.x;

            if (std::abs(onEdge - edgeParamFirst) <= lengthEps ||
                std::abs(onEdge - edgeParamLast) <= lengthEps)
            {
                stations.push_back(straightU ? point.x : point.y);
            }
        }

        std::sort(stations.begin(), stations.end());
        stations.erase(std::unique(stations.begin(), stations.end(),
                                   [&](double a, double b)
                                   {
                                       return std::abs(a - b) <= lengthEps;
                                   }),
                       stations.end());
    }

    const std::size_t cellCount = closed ? rows.size() : rows.size() - 1;

    // 长宽比判定：两 rim 间直方向跨度远大于弧向间距时才值得在直方向建网格。
    // 阈值 8 对应最小角 ~7°：aspect≈5 的普通圆柱 patch（测试里直边虽密但仍是
    // 2 行条带最省）不走网格，只有 200mm 直墙 × 5mm 弧间距这类真细长条才触发。
    double maxSpan = 0.0;
    double meanArc = 0.0;
    {
        double arcSum = 0.0;
        std::size_t arcCount = 0;

        for (std::size_t i = 0; i < rows.size(); ++i)
        {
            const std::size_t next = (i + 1) % rows.size();

            maxSpan = std::max(maxSpan,
                               m_Math.Distance(
                                   data.Mesh.Nodes()[rows[i].first].Point(),
                                   data.Mesh.Nodes()[rows[i].second].Point()));

            if (next == i)
                continue;

            arcSum += m_Math.Distance(
                data.Mesh.Nodes()[rows[i].first].Point(),
                data.Mesh.Nodes()[rows[next].first].Point());
            arcSum += m_Math.Distance(
                data.Mesh.Nodes()[rows[i].second].Point(),
                data.Mesh.Nodes()[rows[next].second].Point());
            arcCount += 2;
        }

        meanArc = arcCount > 0 ? arcSum / arcCount : 0.0;
    }

    const bool slivered = meanArc > 0.0 && maxSpan > 8.0 * meanArc;

    if (!closed && stations.size() > 2 && slivered)
    {
        // 直边已被密度匹配细化：按 (列 × 直向站) 建结构化网格，复用边界节点、
        // 插入内部节点，消除长宽比 40+ 的细长条。
        const std::size_t columnCount = rows.size();
        const std::size_t rowCount = stations.size();
        const std::uint32_t invalid =
            std::numeric_limits<std::uint32_t>::max();

        std::vector<std::vector<std::uint32_t>> grid(
            columnCount, std::vector<std::uint32_t>(rowCount, 0));

        const auto GetNode = [&](std::size_t col, std::size_t r)
            -> std::uint32_t
        {
            const double arcParam = rows[col].parameter;
            const double straightParam = stations[r];
            const double u = straightU ? straightParam : arcParam;
            const double v = straightU ? arcParam : straightParam;

            std::uint32_t id = 0;

            if (FindNode(native, data, u, v, lengthEps, id))
                return id;

            const BpxPoint3d point = surface.Value(u, v);

            if (!m_Math.IsFinite(point))
                return invalid;

            const std::uint32_t newId =
                static_cast<std::uint32_t>(data.Mesh.Nodes().size());

            data.Mesh.Nodes().push_back(BpxMeshNode(point));
            data.NodeUV.push_back(Point2d{u, v, newId});
            return newId;
        };

        for (std::size_t col = 0; col < columnCount; ++col)
        {
            for (std::size_t r = 0; r < rowCount; ++r)
            {
                grid[col][r] = GetNode(col, r);

                if (grid[col][r] == invalid)
                    return Fail("grid-node-invalid");
            }
        }

        for (std::size_t col = 0; col + 1 < columnCount; ++col)
        {
            for (std::size_t r = 0; r + 1 < rowCount; ++r)
            {
                const std::uint32_t a = grid[col][r];
                const std::uint32_t b = grid[col + 1][r];
                const std::uint32_t c = grid[col + 1][r + 1];
                const std::uint32_t d = grid[col][r + 1];

                const double arcCenter =
                    0.5 * (rows[col].parameter + rows[col + 1].parameter);
                const double straightCenter =
                    0.5 * (stations[r] + stations[r + 1]);
                const double centerU = straightU ? straightCenter : arcCenter;
                const double centerV = straightU ? arcCenter : straightCenter;

                const BpxVector3d reference =
                    m_Math.NormalizedOrZero(face.Normal(centerU, centerV));

                if (m_Math.Dot(reference, reference) <= 0.0)
                    return Fail("zero-strip-normal");

                m_TopologyOps.AppendTriangle(data.Mesh, a, b, c, reference);
                m_TopologyOps.AppendTriangle(data.Mesh, a, c, d, reference);
            }
        }
    }
    else
    {
        for (std::size_t i = 0; i < cellCount; ++i)
        {
            const std::size_t next = (i + 1) % rows.size();

            const std::uint32_t a = rows[i].first;
            const std::uint32_t b = rows[next].first;
            const std::uint32_t c = rows[next].second;
            const std::uint32_t d = rows[i].second;

            double center =
                0.5 * (rows[i].parameter + rows[next].parameter);

            if (closed && i + 1 == rows.size())
                center = 0.5 * (rows[i].parameter + rows[next].parameter +
                                period);

            const double centerU = straightU ? centerOther : center;
            const double centerV = straightU ? center : centerOther;

            const BpxVector3d reference =
                m_Math.NormalizedOrZero(face.Normal(centerU, centerV));

            if (m_Math.Dot(reference, reference) <= 0.0)
                return Fail("zero-strip-normal");

            m_TopologyOps.AppendTriangle(data.Mesh, a, b, c, reference);
            m_TopologyOps.AppendTriangle(data.Mesh, a, c, d, reference);
        }
    }

    if (data.Mesh.Triangles().empty())
        return Fail("empty-strip");

    m_TopologyOps.CompactUnusedNodes(data, &outer);
    m_TopologyOps.FillAnalyticNormals(surface, data.NodeUV, data.Mesh);
    return true;
}

double BpxRuledMesher::StationOf(const Point2d& point, bool grainAlongU) const
{
    return grainAlongU ? point.y : point.x;
}

double BpxRuledMesher::GrainOf(const Point2d& point, bool grainAlongU) const
{
    return grainAlongU ? point.x : point.y;
}

std::pair<long long, long long> BpxRuledMesher::KeyOf(double u,
                                                      double v,
                                                      double weldTol) const
{
    const long long ku = static_cast<long long>(std::llround(u / weldTol));
    const long long kv = static_cast<long long>(std::llround(v / weldTol));
    return std::make_pair(ku, kv);
}

void BpxRuledMesher::AlignHoleParameters(
    const BpxSurface3d& surface,
    std::vector<std::vector<Point2d>>& ringUv) const
{
    if (!surface.IsPeriodicU() && !surface.IsPeriodicV())
        return;

    double u0 = 0.0;
    double u1 = 0.0;
    double v0 = 0.0;
    double v1 = 0.0;

    surface.ParameterDomain(u0, u1, v0, v1);

    if (!(u1 > u0 && v1 > v0))
        return;

    const double periodU = u1 - u0;
    const double periodV = v1 - v0;

    double baseU = 0.0;
    double baseV = 0.0;

    for (const Point2d& point : ringUv.front())
    {
        baseU += point.x;
        baseV += point.y;
    }

    baseU /= static_cast<double>(ringUv.front().size());
    baseV /= static_cast<double>(ringUv.front().size());

    for (std::size_t h = 1; h < ringUv.size(); ++h)
    {
        std::vector<Point2d>& ring = ringUv[h];

        double centreU = 0.0;
        double centreV = 0.0;

        for (const Point2d& point : ring)
        {
            centreU += point.x;
            centreV += point.y;
        }

        centreU /= static_cast<double>(ring.size());
        centreV /= static_cast<double>(ring.size());

        long long shiftU = 0;
        long long shiftV = 0;

        if (surface.IsPeriodicU())
        {
            shiftU = static_cast<long long>(
                std::llround((baseU - centreU) / periodU));
        }

        if (surface.IsPeriodicV())
        {
            shiftV = static_cast<long long>(
                std::llround((baseV - centreV) / periodV));
        }

        if (shiftU == 0 && shiftV == 0)
            continue;

        const double offsetU = static_cast<double>(shiftU) * periodU;
        const double offsetV = static_cast<double>(shiftV) * periodV;

        for (Point2d& point : ring)
        {
            point.x += offsetU;
            point.y += offsetV;
        }
    }
}

void BpxRuledMesher::CastStation(const std::vector<Point2d>& ring,
                                 bool grainAlongU,
                                 double station,
                                 double stationTol,
                                 double grainTol,
                                 std::vector<double>& out,
                                 bool& collinear) const
{
    out.clear();
    collinear = false;

    const std::size_t count = ring.size();

    for (std::size_t i = 0; i < count; ++i)
    {
        const Point2d& a = ring[i];
        const Point2d& b = ring[(i + 1) % count];

        const double sa = StationOf(a, grainAlongU) - station;
        const double sb = StationOf(b, grainAlongU) - station;

        const bool aOn = std::abs(sa) <= stationTol;
        const bool bOn = std::abs(sb) <= stationTol;

        if (aOn && bOn)
        {
            // 侧边整条压在站点线上：这条边上的点全在同一条竖直线上
            collinear = true;
            out.push_back(GrainOf(a, grainAlongU));
            out.push_back(GrainOf(b, grainAlongU));
            continue;
        }

        if (aOn)
        {
            out.push_back(GrainOf(a, grainAlongU));
            continue;
        }

        if (bOn)
            continue;

        if ((sa < 0.0) != (sb < 0.0))
        {
            const double t = sa / (sa - sb);
            out.push_back(GrainOf(a, grainAlongU) +
                          t * (GrainOf(b, grainAlongU) -
                               GrainOf(a, grainAlongU)));
        }
    }

    std::sort(out.begin(), out.end());

    std::vector<double> unique;
    unique.reserve(out.size());

    for (double value : out)
    {
        if (unique.empty() ||
            std::abs(value - unique.back()) > grainTol)
        {
            unique.push_back(value);
        }
    }

    out.swap(unique);
}

bool BpxRuledMesher::BuildRuledColumnMesh(
    const BpxTpFace& face,
    const BpxSurface3d& surface,
    const RingData& outer,
    const std::vector<RingData>& holes,
    FaceData& data,
    bool grainAlongU,
    double lengthEps,
    const BpxFaceMeshOptions& options,
    BpxMeshStatus& status) const
{
    (void)options;  // 直纹条带只用固定列宽口径，签名与统一派发保持一致

    const std::size_t nodeMark = data.Mesh.Nodes().size();
    const std::size_t triMark = data.Mesh.Triangles().size();
    const std::size_t uvMark = data.NodeUV.size();

    if (holes.empty())
        return Fail("no-hole", status);

    if (outer.Positions.size() < 6 ||
        outer.StructureUV().size() != outer.Positions.size())
    {
        return Fail("outer-size", status);
    }

    for (const RingData& hole : holes)
    {
        if (hole.Positions.size() < 3 ||
            hole.StructureUV().size() != hole.Positions.size())
        {
            return Fail("hole-size", status);
        }
    }

    // 每条环各存一份参数（拷贝，便于做周期对齐）
    std::vector<std::vector<Point2d>> ringUv;

    ringUv.reserve(1 + holes.size());
    ringUv.push_back(outer.StructureUV());

    for (const RingData& hole : holes)
        ringUv.push_back(hole.StructureUV());

    // 周期对齐：孔的 pcurve 常被写成一整圈之外（±2π），与外环窗口差整周期，
    // 直接求交会得到"0 个交点"。和 refine 里的 1.5 对齐同义，只是这里按环整体平移。
    AlignHoleParameters(surface, ringUv);

    double stationMin = std::numeric_limits<double>::max();
    double stationMax = -stationMin;
    double grainMin = stationMin;
    double grainMax = -stationMin;

    for (const std::vector<Point2d>& ring : ringUv)
    {
        for (const Point2d& point : ring)
        {
            const double s = StationOf(point, grainAlongU);
            const double g = GrainOf(point, grainAlongU);

            stationMin = std::min(stationMin, s);
            stationMax = std::max(stationMax, s);
            grainMin = std::min(grainMin, g);
            grainMax = std::max(grainMax, g);
        }
    }

    const double stationSpan = stationMax - stationMin;
    const double grainSpan = grainMax - grainMin;

    if (!(stationSpan > lengthEps) || !(grainSpan > lengthEps))
        return Fail("span", status);

    // 相邻环（外环 + 孔环）在缺口处的横向参数常常只差 1e-4 级，这种"两根柱子
    // 贴在一起"会生出 0.2µm 宽的针状三角形，并站阈值按横向跨度取 1e-4。
    const double stationTol = std::max(1e-9, 1e-4 * stationSpan);
    // 相邻环点的横向参数常有 1e-4 级的差，够不上一条边却会留下 0.2µm 的针状三角形；
    // 合并阈值按直纹方向跨度取 1e-3，把这些"几乎重合"的交点并成一个。
    const double grainTol = std::max(1e-9, 1e-3 * grainSpan);

    // 站点表：所有环节点的横向参数，按容差去重
    std::vector<double> stations;

    for (const std::vector<Point2d>& ring : ringUv)
    {
        for (const Point2d& point : ring)
            stations.push_back(StationOf(point, grainAlongU));
    }

    std::sort(stations.begin(), stations.end());

    {
        std::vector<double> unique;
        unique.reserve(stations.size());

        for (double value : stations)
        {
            if (unique.empty() ||
                std::abs(value - unique.back()) > stationTol)
            {
                unique.push_back(value);
            }
        }

        if (unique.size() < 2 || unique.size() > 4096)
            return Fail("station-count", status);

        stations.swap(unique);
    }

    // 每站层点：外环上下两层 + 每个孔两层（孔不在此站时退化为同一点）
    const std::size_t levelCount = 2 + 2 * holes.size();

    std::vector<std::vector<double>> stationLevels(stations.size());
    std::vector<double> cross;

    for (std::size_t k = 0; k < stations.size(); ++k)
    {
        const double s0 = stations[k];

        bool outerCollinear = false;
        CastStation(ringUv.front(), grainAlongU, s0, stationTol, grainTol,
                    cross, outerCollinear);

        if (outerCollinear)
        {
            // 站点线正压在侧边上：所有交点都是同一条边的点，取上下两端
            if (cross.size() < 2)
                return Fail("outer-cross", status);

            const double low = cross.front();
            const double high = cross.back();
            cross.resize(2);
            cross[0] = low;
            cross[1] = high;
        }
        if (cross.size() != 2)
        {
            return Fail("outer-cross", status);
        }

        std::vector<double>& levels = stationLevels[k];
        levels.reserve(levelCount);
        levels.push_back(cross.front());

        for (std::size_t h = 0; h < holes.size(); ++h)
        {
            std::vector<double> holeCross;
            bool holeCollinear = false;
            CastStation(ringUv[h + 1], grainAlongU, s0, stationTol, grainTol,
                        holeCross, holeCollinear);

            if (holeCollinear && holeCross.size() > 2)
            {
                const double low = holeCross.front();
                const double high = holeCross.back();
                holeCross.resize(2);
                holeCross[0] = low;
                holeCross[1] = high;
            }

            if (holeCross.size() == 2)
            {
                levels.push_back(holeCross[0]);
                levels.push_back(holeCross[1]);
            }
            else if (holeCross.size() == 1)
            {
                levels.push_back(holeCross[0]);
                levels.push_back(holeCross[0]);
            }
            else if (holeCross.empty())
            {
                // 孔在该站还不存在：退化层贴到最近的孔点高度
                double nearest = grainMin;
                double distance = std::numeric_limits<double>::max();

                for (const Point2d& point : ringUv[h + 1])
                {
                    const double gap =
                        std::abs(StationOf(point, grainAlongU) - s0);

                    if (gap < distance)
                    {
                        distance = gap;
                        nearest = GrainOf(point, grainAlongU);
                    }
                }

                levels.push_back(nearest);
                levels.push_back(nearest);
            }
            else
            {
                return Fail("hole-cross", status);
            }
        }

        levels.push_back(cross.back());

        for (std::size_t i = 0; i + 1 < levels.size(); ++i)
        {
            if (levels[i] > levels[i + 1] + grainTol)
                return Fail("level-order", status);
        }

        // 一层只差几微米的两点会让整列退化成针，直接并到中点
        for (std::size_t i = 0; i + 1 < levels.size(); i += 2)
        {
            if (levels[i + 1] - levels[i] <= grainTol)
            {
                const double mid = 0.5 * (levels[i] + levels[i + 1]);
                levels[i] = mid;
                levels[i + 1] = mid;
            }
        }
    }

    // 环节点先入查找表：层点正好落在环节点上时直接复用，边界与相邻面共点
    const double weldTol = std::max(
        detail::kFaceMeshPointWeld,
        1e-9 * std::max(grainSpan, stationSpan));

    std::map<std::pair<long long, long long>, std::uint32_t> lookup;

    for (const std::vector<Point2d>& ring : ringUv)
    {
        for (const Point2d& point : ring)
            lookup.emplace(KeyOf(point.x, point.y, weldTol), point.source);
    }

    std::vector<std::uint32_t> stationNodes;
    stationNodes.reserve(stations.size() * levelCount);

    for (std::size_t k = 0; k < stations.size(); ++k)
    {
        const double s0 = stations[k];

        for (double g : stationLevels[k])
        {
            const double u = grainAlongU ? g : s0;
            const double v = grainAlongU ? s0 : g;

            const auto entry = lookup.find(KeyOf(u, v, weldTol));

            if (entry != lookup.end())
            {
                stationNodes.push_back(entry->second);
                continue;
            }

            const BpxPoint3d position = surface.Value(u, v);

            if (!m_Math.IsFinite(position))
                return Rollback(data, nodeMark, triMark, uvMark, status);

            Point2d point;
            point.x = u;
            point.y = v;
            point.source =
                static_cast<std::uint32_t>(data.Mesh.Nodes().size());

            data.Mesh.Nodes().push_back(BpxMeshNode(position));
            data.NodeUV.push_back(point);
            lookup.emplace(KeyOf(u, v, weldTol), point.source);
            stationNodes.push_back(point.source);
        }
    }

    // 站与站之间逐层连四边形：退化层只剩一个三角形
    for (std::size_t k = 0; k + 1 < stations.size(); ++k)
    {
        const std::vector<double>& lower = stationLevels[k];
        const std::vector<double>& upper = stationLevels[k + 1];

        const double sMid = 0.5 * (stations[k] + stations[k + 1]);

        for (std::size_t j = 0; j + 1 < lower.size(); j += 2)
        {
            const std::uint32_t a0 = stationNodes[k * levelCount + j];
            const std::uint32_t a1 = stationNodes[k * levelCount + j + 1];
            const std::uint32_t b0 = stationNodes[(k + 1) * levelCount + j];
            const std::uint32_t b1 = stationNodes[(k + 1) * levelCount + j + 1];

            const double gMid =
                0.25 * (lower[j] + lower[j + 1] + upper[j] + upper[j + 1]);

            const double uMid = grainAlongU ? gMid : sMid;
            const double vMid = grainAlongU ? sMid : gMid;

            const BpxVector3d reference =
                m_Math.NormalizedOrZero(face.Normal(uMid, vMid));

            m_TopologyOps.AppendTriangle(data.Mesh, a0, b0, b1, reference);
            m_TopologyOps.AppendTriangle(data.Mesh, a0, b1, a1, reference);
        }
    }

    if (data.Mesh.Triangles().size() == triMark)
        return Rollback(data, nodeMark, triMark, uvMark, status);

    m_TopologyOps.FillAnalyticNormals(surface, data.NodeUV, data.Mesh);

    status = BpxMeshStatus::Ok;

    return true;
}
}  // namespace bpx::mesh
