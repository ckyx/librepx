#include "BpxCoonsBandMesher.h"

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

bool BpxCoonsBandMesher::BuildCoonsBandMesh(
    const BpxTpFace& face,
    const BpxSurface3d& surface,
    const RingData& outer,
    FaceData& data,
    const BpxFaceMeshOptions& options,
    BpxMeshStatus& status) const
{
    (void)options;

    status = BpxMeshStatus::TriangulationFailed;

    std::vector<Point2d> uv = outer.StructureUV();

    if (uv.size() < 12 || outer.Positions.size() != uv.size())
        return false;

    const std::size_t nodeMark = data.Mesh.Nodes().size();
    const std::size_t triangleMark = data.Mesh.Triangles().size();
    const std::size_t uvMark = data.NodeUV.size();

    const auto Rollback = [&]()
    {
        data.Mesh.Nodes().resize(nodeMark);
        data.Mesh.Triangles().resize(triangleMark);
        data.NodeUV.resize(uvMark);
        return false;
    };

    double uLo = uv.front().x;
    double uHi = uLo;
    double vLo = uv.front().y;
    double vHi = vLo;

    for (const Point2d& point : uv)
    {
        uLo = std::min(uLo, point.x);
        uHi = std::max(uHi, point.x);
        vLo = std::min(vLo, point.y);
        vHi = std::max(vHi, point.y);
    }

    const double uWidth = uHi - uLo;
    const double vWidth = vHi - vLo;

    if (!(uWidth > 1e-12) || !(vWidth > 1e-12))
        return false;

    std::array<std::size_t, 4> corners{0, 0, 0, 0};

    if (!m_UvGeometry.TrimmedBandCorners(uv, uWidth, vWidth, corners))
        return false;

    std::array<std::vector<Point2d>, 4> chains;
    m_UvGeometry.SliceRing(uv, corners, chains);

    const std::size_t columns = chains[0].size();
    std::size_t rows = chains[1].size();

    if (columns < 3 || rows < 2 || chains[2].size() != columns ||
        chains[3].size() != rows)
    {
        return false;
    }

    // 可展侧链稀疏化：圆柱内孔这类面的两条直母线在采样器里被细分成几十个点，
    // Coons 网格就整片跟着变密（实测 33×35）。这里只在**直**侧链上按 4 倍边界
    // 边长重采样，两侧同步；新点严格落在原直线上，与邻面只差 T-junction，不会
    // 出现可见缝隙。
    if (rows >= 2)
    {
        std::vector<double> ringEdges;
        bool straight = true;
        bool nearStraight = true;

        for (std::size_t side = 1; side <= 3 && straight; side += 2)
        {
            const std::vector<Point2d>& chain = chains[side];

            const BpxPoint3d& pa =
                data.Mesh.Nodes()[chain.front().source].Point();
            const BpxPoint3d& pb = data.Mesh.Nodes()[chain.back().source].Point();

            const double length = m_Math.Distance(pa, pb);

            if (!(length > 0.0))
            {
                straight = false;
                break;
            }

            const BpxPoint3d chordMid(0.5 * (pa.X() + pb.X()),
                                      0.5 * (pa.Y() + pb.Y()),
                                      0.5 * (pa.Z() + pb.Z()));

            const BpxPoint3d projected =
                surface.Value(chain.front().x,
                              0.5 * (chain.front().y + chain.back().y));

            const double deviation =
                m_Math.IsFinite(projected)
                    ? m_Math.Distance(projected, chordMid)
                    : std::numeric_limits<double>::infinity();

            if (deviation > 0.015 * length)
                straight = false;

            // 加密（加行）对横向偏差不敏感，放宽到 5%：c17/c19 的鞍形短边上
            // 只差 1.6% 就被判"不直"，整张面就剩 2 行 64 个细长三角。
            if (deviation > 0.05 * length)
                nearStraight = false;
        }

        if (straight || (nearStraight && rows <= 8))
        {
            // 目标边长取**列链**（圆弧侧）中位边长，不能用整个环的中位数：环上
            // 已包含两条 271mm 的直母线，会把中位数抬到 30mm 以上，量化后变成
            // 11:1 的细长条。
            for (const std::vector<Point2d>* chain : {&chains[0], &chains[2]})
            {
                for (std::size_t i = 0; i + 1 < chain->size(); ++i)
                {
                    const double length = m_Math.Distance(
                        data.Mesh.Nodes()[(*chain)[i].source].Point(),
                        data.Mesh.Nodes()[(*chain)[i + 1].source].Point());

                    if (length > 1e-9)
                        ringEdges.push_back(length);
                }
            }

            if (ringEdges.empty())
                return Rollback();

            std::sort(ringEdges.begin(), ringEdges.end());

            const double target = ringEdges[ringEdges.size() / 2] * 3.0;

            double sideLength = 0.0;

            for (std::size_t side = 1; side <= 3; side += 2)
            {
                const std::vector<Point2d>& chain = chains[side];
                sideLength = std::max(
                    sideLength,
                    m_Math.Distance(
                        data.Mesh.Nodes()[chain.front().source].Point(),
                        data.Mesh.Nodes()[chain.back().source].Point()));
            }

            const std::size_t wanted = static_cast<std::size_t>(
                std::max(2.0, std::ceil(sideLength / target)));

            if (wanted >= 2 && wanted != rows && wanted <= 96)
            {
                for (std::size_t side = 1; side <= 3; side += 2)
                {
                    std::vector<Point2d>& chain = chains[side];

                    const double uA = chain.front().x;
                    const double uB = chain.back().x;
                    const double vA = chain.front().y;
                    const double vB = chain.back().y;

                    std::vector<Point2d> rebuilt;
                    rebuilt.reserve(wanted);

                    for (std::size_t j = 0; j < wanted; ++j)
                    {
                        if (j == 0 || j + 1 == wanted)
                        {
                            rebuilt.push_back(j == 0 ? chain.front()
                                                     : chain.back());
                            continue;
                        }

                        const double t = static_cast<double>(j) /
                                         static_cast<double>(wanted - 1);
                        const double u = uA + t * (uB - uA);
                        const double v = vA + t * (vB - vA);
                        const BpxPoint3d position = surface.Value(u, v);

                        if (!m_Math.IsFinite(position))
                        {
                            rebuilt.clear();
                            break;
                        }

                        Point2d point;
                        point.x = u;
                        point.y = v;
                        point.source = static_cast<std::uint32_t>(
                            data.Mesh.Nodes().size());
                        data.Mesh.Nodes().push_back(BpxMeshNode(position));
                        data.NodeUV.push_back(point);
                        rebuilt.push_back(point);
                    }

                    if (rebuilt.empty())
                        return Rollback();

                    chain.swap(rebuilt);
                }

                rows = wanted;

            }
        }
    }

    const std::size_t m = columns - 1;
    const std::size_t k = rows - 1;

    // 环在 uv 里的走向：单元三角形的有向面积必须与它同号，否则说明 Coons
    // 把某块区域折到了环外（整张放弃）。
    double twiceArea = 0.0;

    for (std::size_t i = 0; i < uv.size(); ++i)
    {
        const Point2d& p = uv[i];
        const Point2d& q = uv[(i + 1) % uv.size()];

        twiceArea += p.x * q.y - q.x * p.y;
    }

    const double ringSign = twiceArea >= 0.0 ? 1.0 : -1.0;

    // 单元数上限：斜四边形之外的病态环（比如整圈周期面）直接放弃
    if (m * k > 200000)
        return false;

    const BpxVector3d reference =
        m_Math.NormalizedOrZero(face.Normal(0.5 * (uLo + uHi),
                                             0.5 * (vLo + vHi)));

    // 网格节点表；边界节点直接取环上的 node id，内点新建。
    std::vector<std::uint32_t> ids((m + 1) * (k + 1),
                                   std::numeric_limits<std::uint32_t>::max());

    const auto NodeAt = [&](std::size_t i, std::size_t j) -> std::uint32_t
    {
        std::uint32_t& id = ids[j * (m + 1) + i];

        if (id != std::numeric_limits<std::uint32_t>::max())
            return id;

        const double s = static_cast<double>(i) / static_cast<double>(m);
        const double t = static_cast<double>(j) / static_cast<double>(k);

        const Point2d& c0 = chains[0][i];
        const Point2d& c1 = chains[1][j];
        const Point2d& c2 = chains[2][m - i];
        const Point2d& c3 = chains[3][k - j];

        const double x = (1.0 - t) * c0.x + t * c2.x + (1.0 - s) * c3.x +
                         s * c1.x -
                         ((1.0 - s) * (1.0 - t) * chains[0][0].x +
                          s * (1.0 - t) * chains[0][m].x +
                          s * t * chains[1][k].x +
                          (1.0 - s) * t * chains[3][0].x);

        const double y = (1.0 - t) * c0.y + t * c2.y + (1.0 - s) * c3.y +
                         s * c1.y -
                         ((1.0 - s) * (1.0 - t) * chains[0][0].y +
                          s * (1.0 - t) * chains[0][m].y +
                          s * t * chains[1][k].y +
                          (1.0 - s) * t * chains[3][0].y);

        const BpxPoint3d position = surface.Value(x, y);

        if (!m_Math.IsFinite(position))
            return std::numeric_limits<std::uint32_t>::max();

        id = static_cast<std::uint32_t>(data.Mesh.Nodes().size());
        data.Mesh.Nodes().push_back(BpxMeshNode(position));
        data.NodeUV.push_back(Point2d{x, y, id});

        return id;
    };

    // 边界节点复用环上的 id（source），内点才新建
    for (std::size_t i = 0; i <= m; ++i)
    {
        ids[i] = chains[0][i].source;
        ids[k * (m + 1) + i] = chains[2][m - i].source;
    }

    for (std::size_t j = 0; j <= k; ++j)
    {
        ids[j * (m + 1)] = chains[3][k - j].source;
        ids[j * (m + 1) + m] = chains[1][j].source;
    }

    std::size_t emitted = 0;

    for (std::size_t j = 0; j < k; ++j)
    {
        for (std::size_t i = 0; i < m; ++i)
        {
            const std::uint32_t a = NodeAt(i, j);
            const std::uint32_t b = NodeAt(i + 1, j);
            const std::uint32_t c = NodeAt(i + 1, j + 1);
            const std::uint32_t d = NodeAt(i, j + 1);

            if (a == std::numeric_limits<std::uint32_t>::max() ||
                b == std::numeric_limits<std::uint32_t>::max() ||
                c == std::numeric_limits<std::uint32_t>::max() ||
                d == std::numeric_limits<std::uint32_t>::max())
            {
                return Rollback();
            }

            // uv 里单元翻转 = Coons 混合在斜四边形上退化，整张放弃
            const Point2d& pa = data.NodeUV[a];
            const Point2d& pb = data.NodeUV[b];
            const Point2d& pc = data.NodeUV[c];
            const Point2d& pd = data.NodeUV[d];

            const double cross1 =
                (pb.x - pa.x) * (pc.y - pa.y) - (pb.y - pa.y) * (pc.x - pa.x);
            const double cross2 =
                (pc.x - pa.x) * (pd.y - pa.y) - (pc.y - pa.y) * (pd.x - pa.x);

            if (!(cross1 * ringSign > 0.0) || !(cross2 * ringSign > 0.0))
                return Rollback();

            m_TopologyOps.AppendTriangle(data.Mesh, a, b, c, reference);
            m_TopologyOps.AppendTriangle(data.Mesh, a, c, d, reference);
            emitted += 2;
        }
    }

    if (emitted == 0)
        return Rollback();

    status = BpxMeshStatus::Ok;
    return true;
}

// ---------------------------------------------------------------------------
// 整面环形缝合（"两条自由曲线夹一条带 + 中间一个窗口"的面）
// ---------------------------------------------------------------------------
// 这类面的外环 4 条链里只有 2 条等 u 的 rail，另 2 条是与相邻零件相交得到的
// 鞍形曲线（既非等 u 也非等 v），结构网格识别不出，会落到耳切兜底：一片跨半
// 张面的扇形三角 + 细长条 + 缺块。外环与孔环自身就是一个环带，直接按转角把
// 两环缝起来，三角形只跨局部、只用已有环节点、拓扑是双射（面积可校验）。
}  // namespace bpx::mesh
