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
#include "BpxNs.h"

namespace BpxNsMesh
{

using BpxNsMeshDetail::FaceData;
using BpxNsMeshDetail::Point2d;
using BpxNsMeshDetail::RingData;

namespace
{
constexpr double kPi = 3.14159265358979323846;
}

bool BpxRuledMesher::Fail(const char* reason) const
{
    if (std::getenv("BPX_MESH_TRACE") != nullptr)
        std::fprintf(stderr, "[ruled] fail (%s)\n", reason);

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

bool BpxRuledMesher::BuildZipStrip(const BpxTpFace& face,
                                   const BpxSurface3d& surface,
                                   const std::vector<Point2d>& native,
                                   FaceData& data,
                                   bool straightU,
                                   double lengthEps,
                                   double arcFirst,
                                   double arcLast,
                                   RingData& outer) const
{
    struct ChainNode
    {
        double arc = 0.0;      // 弧向参数
        double travel = 0.0;   // 沿链累计的 3D 长度，用于两链配对的进度
        std::uint32_t id = 0;
    };

    const auto NodePoint = [&](std::uint32_t id) -> const BpxPoint3d&
    {
        return data.Mesh.Nodes()[id].Point();
    };

    // 进度归一化：按 3D 累计长度算，两条链采样数不同也能逐段配对。
    const auto Accumulate = [&](std::vector<ChainNode>& chain)
    {
        double travel = 0.0;

        for (std::size_t i = 0; i < chain.size(); ++i)
        {
            if (i > 0)
                travel += BpxNsMeshDetail::PointDistance(NodePoint(chain[i - 1].id),
                                        NodePoint(chain[i].id));

            chain[i].travel = travel;
        }

        return travel;
    };

    std::vector<ChainNode> chainA;
    std::vector<ChainNode> chainB;

    // 首选"两条等参数弧"的环（普通柱面/锥面 patch、整圈柱面）：直向参数就是
    // 两条弧所在的常量线，采样对不齐时再用累计长度配对。
    double arcMin = straightU ? native.front().y : native.front().x;
    double arcMax = arcMin;

    for (const Point2d& point : native)
    {
        const double arc = straightU ? point.y : point.x;
        arcMin = std::min(arcMin, arc);
        arcMax = std::max(arcMax, arc);
    }

        if (!(arcMax - arcMin > 0.0))
            return Fail("strip-arc-span");

    bool twoRims = true;

    for (const Point2d& point : native)
    {
        const double arc = straightU ? point.y : point.x;
        const double onStraight = straightU ? point.x : point.y;
        const bool onA = std::abs(onStraight - arcFirst) <= lengthEps;
        const bool onB = std::abs(onStraight - arcLast) <= lengthEps;

        if (onA || onB)
        {
            ChainNode node;
            node.arc = arc;
            node.id = point.source;
            (onA ? chainA : chainB).push_back(node);
            continue;
        }

        // 接缝上被密度匹配细化出来的节点落在弧向两端，丢掉不用：接缝是直的，
        // 收尾的边界修整会把它们补回边界边上。
        if (std::abs(arc - arcMin) > lengthEps &&
            std::abs(arc - arcMax) > lengthEps)
        {
            twoRims = false;
            break;
        }
    }

    if (twoRims)
    {
        const auto SortByArc = [](std::vector<ChainNode>& chain)
        {
            std::stable_sort(chain.begin(), chain.end(),
                             [](const ChainNode& a, const ChainNode& b)
                             { return a.arc < b.arc; });
        };

        SortByArc(chainA);
        SortByArc(chainB);

        if (chainA.size() < 2 || chainB.size() < 2)
            return Fail("strip-rim-short");
    }
    else
    {
        // 直向曲率为 0、但两条边界不是"等参数弧"的面（孔壁：下端标准圆、上端
        // 与外表面相交的曲线）。环仍是"两条弧链 + 两条接缝"，用最尖的四个拐
        // 点把环分四段，取对位两条长链当弧，直向依旧只出一排。
        chainA.clear();
        chainB.clear();

        double uMin = native.front().x, uMax = uMin;
        double vMin = native.front().y, vMax = vMin;

        for (const Point2d& point : native)
        {
            uMin = std::min(uMin, point.x);
            uMax = std::max(uMax, point.x);
            vMin = std::min(vMin, point.y);
            vMax = std::max(vMax, point.y);
        }

        const double uWidth = uMax - uMin;
        const double vWidth = vMax - vMin;

        if (!(uWidth > 0.0) || !(vWidth > 0.0))
            return Fail("strip-band-zero");

        std::array<std::size_t, 4> corners{0, 0, 0, 0};

        if (!m_UvGeometry.TrimmedBandCorners(native, uWidth, vWidth, corners))
            return Fail("strip-corners");

        std::array<std::vector<Point2d>, 4> chains;

        m_UvGeometry.SliceRing(native, corners, chains);

        // 两条"弧"是对位的两段（0/2 或 1/3），取 3D 更长的一对。
        double length02 = 0.0;
        double length13 = 0.0;

        for (std::size_t c = 0; c < 4; ++c)
        {
            double length = 0.0;

            for (std::size_t i = 1; i < chains[c].size(); ++i)
                length += BpxNsMeshDetail::PointDistance(NodePoint(chains[c][i - 1].source),
                                        NodePoint(chains[c][i].source));

            (c % 2 == 0 ? length02 : length13) += length;
        }

        const std::size_t firstIndex = length02 >= length13 ? 0 : 1;

        for (std::size_t k = 0; k < 2; ++k)
        {
            const std::vector<Point2d>& run = chains[firstIndex + 2 * k];
            std::vector<ChainNode>& chain = k == 0 ? chainA : chainB;

            for (const Point2d& point : run)
            {
                ChainNode node;
                node.arc = straightU ? point.y : point.x;
                node.id = point.source;
                chain.push_back(node);
            }
        }

        if (chainA.size() < 2 || chainB.size() < 2)
            return Fail("strip-chain-short");

        // 两条链在环上反向走，配对前把后一条翻转，免得三角跨满整条带。
        if (BpxNsMeshDetail::PointDistance(NodePoint(chainA.front().id),
                          NodePoint(chainB.front().id)) >
            BpxNsMeshDetail::PointDistance(NodePoint(chainA.front().id),
                          NodePoint(chainB.back().id)))
        {
            std::reverse(chainB.begin(), chainB.end());
        }
    }

    const double travelA = Accumulate(chainA);
    const double travelB = Accumulate(chainB);

    if (!(travelA > 0.0) || !(travelB > 0.0))
        return false;

    const auto Progress = [](const std::vector<ChainNode>& chain,
                             std::size_t index,
                             double total)
    {
        return chain[index].travel / total;
    };

    // 三角的参考法向取三个顶点 UV 的中点；直向（零曲率方向）的单元数恒为 1。
    const auto ReferenceNormal = [&](std::uint32_t a,
                                     std::uint32_t b,
                                     std::uint32_t c)
    {
        const Point2d center{(data.NodeUV[a].x + data.NodeUV[b].x +
                              data.NodeUV[c].x) / 3.0,
                             (data.NodeUV[a].y + data.NodeUV[b].y +
                              data.NodeUV[c].y) / 3.0,
                             0};
        return m_Math.NormalizedOrZero(face.Normal(center.x, center.y));
    };

    struct ZipTriangle
    {
        std::uint32_t a = 0;
        std::uint32_t b = 0;
        std::uint32_t c = 0;
    };

    // 先排拉链再落三角：带子一旦跨出裁剪边界就会切进曲面，所以在写进网格前
    // 检查每条"跨带边"的中点是否还落在环内，落在外头就整条带不要。
    std::vector<ZipTriangle> plan;

    {
        std::size_t i = 0;
        std::size_t j = 0;

        while (i + 1 < chainA.size() || j + 1 < chainB.size())
        {
            const double nextA =
                i + 1 < chainA.size()
                    ? Progress(chainA, i + 1, travelA)
                    : std::numeric_limits<double>::infinity();
            const double nextB =
                j + 1 < chainB.size()
                    ? Progress(chainB, j + 1, travelB)
                    : std::numeric_limits<double>::infinity();

            ZipTriangle triangle;
            triangle.a = chainA[i].id;
            triangle.b = chainB[j].id;

            if (nextA <= nextB)
            {
                triangle.c = chainA[i + 1].id;
                ++i;
            }
            else
            {
                triangle.c = chainB[j + 1].id;
                ++j;
            }

            plan.push_back(triangle);
        }
    }

    if (plan.empty())
        return Fail("empty-strip");

    // 写进网格前先验一遍每条跨带边：中点必须留在裁剪区域内，长度也要和其余跨带
    // 边处于同一量级。直向曲率为 0 的面，跨带边长度就是被两条弧夹住的那段母线，
    // 一条带里应当彼此接近；中点跑出区域、或某条边突然长出好几倍，说明带子横穿
    // 了被裁掉的部分（或把不相邻的两段弧接在一起），整条带作废、交回 Delaunay。
    {
        std::vector<double> rungLengths;
        std::vector<double> rungSags;
        std::vector<Point2d> rungUvs;

        std::size_t i = 0;
        std::size_t j = 0;

        while (i + 1 < chainA.size() || j + 1 < chainB.size())
        {
            const Point2d uvA = data.NodeUV[chainA[i].id];
            const Point2d uvB = data.NodeUV[chainB[j].id];

            double arcA = straightU ? uvA.y : uvA.x;
            double arcB = straightU ? uvB.y : uvB.x;
            const double turn = arcA < arcB ? 2.0 * kPi : -2.0 * kPi;

            if ((straightU ? surface.IsPeriodicV() : surface.IsPeriodicU()) &&
                std::abs(arcA - arcB) > kPi)
            {
                arcB += turn;
            }

            rungLengths.push_back(BpxNsMeshDetail::PointDistance(NodePoint(chainA[i].id),
                                                        NodePoint(chainB[j].id)));
            rungUvs.push_back(Point2d{(uvA.x + uvB.x) / 2.0, (uvA.y + uvB.y) / 2.0,
                                      0});

            // 直向曲率为 0 时这条跨带边本身就贴面，弦中点离面只允许是"弧向错半格"
            // 那点弧矢；离面相对边长超过百分之几，说明它其实斜穿了整块面。
            const BpxPoint3d& pa = NodePoint(chainA[i].id);
            const BpxPoint3d& pb = NodePoint(chainB[j].id);
            const BpxPoint3d rungMid((pa.X() + pb.X()) * 0.5,
                                     (pa.Y() + pb.Y()) * 0.5,
                                     (pa.Z() + pb.Z()) * 0.5);

            double cu = 0.0;
            double cv = 0.0;
            double sag = std::numeric_limits<double>::infinity();

            if (surface.Project(rungMid, cu, cv))
                sag = rungMid.Distance2(surface.Value(cu, cv));

            rungSags.push_back(sag);

            const double nextA =
                i + 1 < chainA.size()
                    ? Progress(chainA, i + 1, travelA)
                    : std::numeric_limits<double>::infinity();
            const double nextB =
                j + 1 < chainB.size()
                    ? Progress(chainB, j + 1, travelB)
                    : std::numeric_limits<double>::infinity();

            (nextA <= nextB ? i : j) += 1;
        }

        std::vector<double> sorted = rungLengths;
        std::sort(sorted.begin(), sorted.end());

        const double median =
            sorted.empty() ? 0.0 : sorted[sorted.size() / 2];
        const double longest = sorted.empty() ? 0.0 : sorted.back();

        if (median <= 0.0 || longest > 2.0 * median)
            return Fail("strip-rung-skewed");

        for (std::size_t r = 0; r < rungLengths.size(); ++r)
        {
            if (!(rungSags[r] <= 0.05 * rungLengths[r]))
            {
                if (std::getenv("BPX_MESH_TRACE") != nullptr)
                {
                    std::fprintf(stderr,
                                 "[strip] rung-off len=%.4f sag=%.4f\n",
                                 rungLengths[r], rungSags[r]);
                }

                return Fail("strip-rung-off-surface");
            }
        }

        for (std::size_t r = 0; r < rungUvs.size(); ++r)
        {
            // u 跨接缝时按周期折回，免得中点落到区域外。
            Point2d uv = rungUvs[r];

            if ((straightU ? surface.IsPeriodicV() : surface.IsPeriodicU()) &&
                !BpxNsMeshDetail::PointInsideRegion(native, {}, uv.x, uv.y, lengthEps))
            {
                const double period = 2.0 * kPi;
                const double turn = uv.x > 0.0 ? -period : period;
                const Point2d shifted{uv.x + turn, uv.y, 0};

                if (BpxNsMeshDetail::PointInsideRegion(native, {}, shifted.x, shifted.y,
                                              lengthEps))
                {
                    uv = shifted;
                }
            }

            if (!BpxNsMeshDetail::PointInsideRegion(native, {}, uv.x, uv.y, lengthEps))
            {
                if (std::getenv("BPX_MESH_TRACE") != nullptr)
                {
                    std::fprintf(stderr,
                                 "[strip] leaves-trim uv=(%.4f,%.4f) "
                                 "len=%.4f med=%.4f\n",
                                 uv.x, uv.y, rungLengths[r], median);
                }

                return Fail("strip-leaves-trim");
            }
        }
    }

    for (const ZipTriangle& triangle : plan)
    {
        const BpxVector3d reference =
            ReferenceNormal(triangle.a, triangle.b, triangle.c);

        if (m_Math.Dot(reference, reference) <= 0.0)
            return Fail("zero-strip-normal");

        m_TopologyOps.AppendTriangle(data.Mesh, triangle.a, triangle.b,
                                     triangle.c, reference);
    }

    m_TopologyOps.CompactUnusedNodes(data, &outer);
    m_TopologyOps.FillAnalyticNormals(surface, data.NodeUV, data.Mesh);
    return true;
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

            const bool has0 =
                FindNode(native, data, u, vFirst, lengthEps, row.first);
            const bool has1 = has0 &&
                FindNode(native, data, u, vLast, lengthEps, row.second);

            if (!has0 || !has1)
            {
                if (std::getenv("BPX_MESH_TRACE") != nullptr)
                    std::fprintf(stderr,
                                 "[strip-col] u=%.5f v0=%.4f v1=%.4f eps=%.6f "
                                 "cols=%zu has0=%d has1=%d\n",
                                 u, vFirst, vLast, lengthEps, columns.size(),
                                 has0 ? 1 : 0, has1 ? 1 : 0);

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
                                     double lengthEps,
                                     bool forceStrip) const
{
    // 环的 UV 先做一次周期归约：周期方向的接缝会同时出现在 u≈+π 与 u≈-π
    // （或 v 的同类），不归约就永远判不成轴对齐矩形。归约只改这一份副本，
    // 后面的矩形判定、列站归并和节点查找都用它，节点 id 仍来自 data.Mesh。
    std::vector<Point2d> native = outer.StructureUV();

    if (native.size() < 4 || outer.Positions.size() != native.size())
        return Fail("ring-size");

    {
        const bool arcPeriodic = straightU ? surface.IsPeriodicV()
                                           : surface.IsPeriodicU();

        if (arcPeriodic)
        {
            double uMin = 0.0;
            double uMax = 0.0;
            double vMin = 0.0;
            double vMax = 0.0;
            surface.ParameterDomain(uMin, uMax, vMin, vMax);

            const double period = straightU ? (vMax - vMin) : (uMax - uMin);

            if (period > 0.0)
            {
                double arcMin = straightU ? native.front().y : native.front().x;

                for (const Point2d& point : native)
                    arcMin = std::min(arcMin, straightU ? point.y : point.x);

                const auto Wrap = [&](double value)
                {
                    const double offset = std::fmod(value - arcMin, period);
                    return arcMin + (offset < 0.0 ? offset + period : offset);
                };

                for (Point2d& point : native)
                {
                    if (straightU)
                        point.y = Wrap(point.y);
                    else
                        point.x = Wrap(point.x);
                }
            }
        }
    }

    // 结构判定容差独立于节点匹配：pcurve 反算到一个"原本共线"的弧时会留下
    // 1e-3 量级的 u/v 抖动，用 LengthEpsilon 会把整条弧判成"不在边界线上"。
    // 这里按环在参数域的跨度取 1e-5 的宽容差，只用于"矩形/列簇"判定与列站
    // 归并；相邻站距远大于它，不会并站。
    double structureSpan = 0.0;
    {
        double u0 = native.front().x, u1 = u0;
        double v0 = native.front().y, v1 = v0;

        for (const Point2d& point : native)
        {
            u0 = std::min(u0, point.x);
            u1 = std::max(u1, point.x);
            v0 = std::min(v0, point.y);
            v1 = std::max(v1, point.y);
        }

        structureSpan = std::max(u1 - u0, v1 - v0);
    }

    const double structureEps = std::max(lengthEps, 1e-5 * structureSpan);

    std::vector<double> us;
    std::vector<double> vs;

    if (!BpxNsMeshDetail::IsAxisAlignedRectangle(native, structureEps, us, vs) ||
        us.size() < 2 || vs.size() < 2)
    {
        if (std::getenv("BPX_MESH_TRACE") != nullptr)
        {
            double u0 = native.front().x, u1 = u0;
            double v0 = native.front().y, v1 = v0;

            for (const Point2d& point : native)
            {
                u0 = std::min(u0, point.x);
                u1 = std::max(u1, point.x);
                v0 = std::min(v0, point.y);
                v1 = std::max(v1, point.y);
            }

            double worst = 0.0;

            for (const Point2d& point : native)
            {
                const double du = std::min(std::abs(point.x - u0),
                                           std::abs(point.x - u1));
                const double dv = std::min(std::abs(point.y - v0),
                                           std::abs(point.y - v1));
                worst = std::max(worst, std::min(du, dv));
            }

            std::fprintf(stderr,
                         "[strip] native=%zu u=[%.4f,%.4f] v=[%.4f,%.4f] "
                         "periodicU=%d periodicV=%d worst-off=%.6f eps=%.6f\n",
                         native.size(), u0, u1, v0, v1,
                         surface.IsPeriodicU() ? 1 : 0,
                         surface.IsPeriodicV() ? 1 : 0, worst, structureEps);
        }

        // 不是"等参数两条弧"的矩形环，也可能仍是直纹带：典型是孔壁——下端标准
        // 圆、上端与外表面相交的曲线环，直向（母线）曲率恒为 0。交给拉链按四角
        // 切链试一次；跨出裁剪边界的带会被拒，退回 Delaunay。
        if (BuildZipStrip(face, surface, native, data, straightU, structureEps,
                          straightU ? us.front() : vs.front(),
                          straightU ? us.back() : vs.back(), outer))
        {
            return true;
        }

        return Fail("not-axis-rectangle");
    }

    std::vector<StripRow> rows;

    if (!CollectStripRows(native, data, straightU, structureEps, us, vs, rows))
    {
        // 两条弧链的站点没有一一对应（弧向采样数不同、接缝处偏半格）：1:1 方格
        // 建不出来，但带面本身成立。改成两链拉链——每次推进相对进度落后的那条
        // 链，三角照样从一条弧跨到另一条弧，直方向的单元数依旧是 1。
        if (BuildZipStrip(face, surface, native, data, straightU, structureEps,
                          straightU ? us.front() : vs.front(),
                          straightU ? us.back() : vs.back(), outer))
        {
            return true;
        }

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

    if (periodic && period > 0.0 && rows.size() >= 2)
    {
        const double weld =
            std::max(BpxNsMeshDetail::kFaceMeshPointWeld, lengthEps * 10.0);

        // 首尾若是同一个接缝站（环采样把重合端点保留成了重复行），先去掉这一行。
        const BpxPoint3d& first1 =
            data.Mesh.Nodes()[rows.front().first].Point();
        const BpxPoint3d& second1 =
            data.Mesh.Nodes()[rows.front().second].Point();
        const BpxPoint3d& first2 =
            data.Mesh.Nodes()[rows.back().first].Point();
        const BpxPoint3d& second2 =
            data.Mesh.Nodes()[rows.back().second].Point();

        const bool seamDuplicate =
            m_Math.Distance2(first1, first2) <= weld &&
            m_Math.Distance2(second1, second2) <= weld;

        if (seamDuplicate)
            rows.pop_back();

        // 整圈判定：首尾之间按周期绕回的那段弧隙要和相邻站距同量级，才把末行绕
        // 回首行补成一圈；扇区两条直边之间的弧隙很大，不能绕回。环采样阶段已经
        // 把接缝重合端点焊掉，rows 首尾不再是 u≈period 的重复站，所以不能再用
        // “gap≈period”判断整圈。
        if (rows.size() >= 2)
        {
            double stepSum = 0.0;
            double stepMax = 0.0;

            for (std::size_t i = 1; i < rows.size(); ++i)
            {
                double step = rows[i].parameter - rows[i - 1].parameter;
                if (step < 0.0)
                    step += period;

                stepSum += step;
                stepMax = std::max(stepMax, step);
            }

            const double meanStep =
                stepSum / static_cast<double>(rows.size() - 1);
            const double stepRef = std::max(meanStep, 0.5 * stepMax);

            double wrapGap =
                period - (rows.back().parameter - rows.front().parameter);
            if (wrapGap < 0.0)
                wrapGap += period;

            const double wrapTol = std::max(
                std::max(lengthEps * 10.0, period * 1e-6), 1.5 * stepRef);

            if (wrapGap <= wrapTol)
            {
                closed = true;
            }
            else if (std::getenv("BPX_MESH_TRACE") != nullptr)
            {
                std::fprintf(stderr,
                             "[strip] sector skip wrapGap=%.4f meanStep=%.4f "
                             "period=%.4f rows=%zu\n",
                             wrapGap, meanStep, period, rows.size());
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

            if (std::abs(onEdge - edgeParamFirst) <= structureEps ||
                std::abs(onEdge - edgeParamLast) <= structureEps)
            {
                stations.push_back(straightU ? point.x : point.y);
            }
        }

        std::sort(stations.begin(), stations.end());
        stations.erase(std::unique(stations.begin(), stations.end(),
                                   [&](double a, double b)
                                   {
                                       return std::abs(a - b) <= structureEps;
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

    // forceStrip：直方向曲率为 0 时，该方向的单元数只能是 1——整条带只留
    // 两条弧链之间的一排三角，不按长宽比补行（补了就等于在零曲率方向插格）。
    if (!closed && stations.size() > 2 && slivered && !forceStrip)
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
}  // namespace BpxNsMesh

