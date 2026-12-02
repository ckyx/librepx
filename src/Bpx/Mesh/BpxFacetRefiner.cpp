#ifndef _CRT_SECURE_NO_WARNINGS
#define _CRT_SECURE_NO_WARNINGS
#endif

#include "BpxFacetRefiner.h"

#include "BpxMeshDomain.h"
#include "BpxMeshDomain.h"
#include "BpxMeshRobust.h"
#include "BpxTriangulationOps.h"
#include "BpxSurface3d.h"
#include "BpxSurfaceDerivativeAlgo.h"
#include "BpxTpFace.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#include "BpxNs.h"

namespace BpxNsMesh
{

using BpxNsMeshDetail::FaceData;
using BpxNsMeshDetail::Point2d;
using BpxNsMeshDetail::RefineTuning;
using BpxNsMeshDetail::RingData;

constexpr std::uint32_t kInvalidNode = 0xFFFFFFFFu;

std::uint64_t BpxFacetRefiner::TriKey(std::uint32_t a,
                                      std::uint32_t b,
                                      std::uint32_t c) const
{
    return m_Keys.Triangle(a, b, c);
}

/// 参数域三角化的曲面绑定：参数点 → 三维位置，目标边长整面统一
/**
 * @brief 裁剪面细化：耳切定拓扑，再沿最长边二分 + 参数域平滑
 *
 * 耳切的拓扑一定是对的（边界就是裁剪环的逐个节点），问题只在大面身上：
 * 内部一个点都没有，三角形又细又长地横跨整张面。这里沿最长边二分（Rivara
 * 的思路，中点落在曲面原生参数域上、位置由 `surface.Value` 给出），环上
 * 节点一律不动，最后几轮拉普拉斯平滑把内部点摊匀。
 *
 * 整个过程只做"插入中点"和"移动内部点"两件事：不删三角形、不重新三角化，
 * 所以对任意裁剪拓扑都不会叠出重叠面——这正是约束 Delaunay 在"约束边贴着
 * 点集凸包边界"时做不到的地方。
 */
bool BpxFacetRefiner::RefineTrimmedFacets(
    const BpxSurface3d& surface,
    const std::vector<RingData>& rings,
    const BpxTpFace& face,
    FaceData& data,
    std::size_t triangleBegin,
    const BpxMeshOptions& options,
    BpxMeshStatus& status) const
{

    status = BpxMeshStatus::TriangulationFailed;

    const std::size_t entryTriangles = data.Mesh.Triangles().size();

    const auto Trace = [&](const char* what)
    {
        if (std::getenv("BPX_MESH_TRACE") != nullptr)
            std::fprintf(stderr, "[refiner] %s tris=%zu\n", what,
                         data.Mesh.Triangles().size() - entryTriangles);
    };

    const auto Bail = [&](const char* why, double a = 0.0, double b = 0.0)
    {
        if (std::getenv("BPX_MESH_TRACE") != nullptr)
            std::fprintf(stderr, "[refiner] bail=%s a=%.4f b=%.4f\n", why, a, b);

        return false;
    };

    if (rings.empty() || rings.front().Positions.size() < 3)
        return Bail("no-ring");

    const std::size_t nodeCount = data.Mesh.Nodes().size();

    // 1. 节点 → 曲面原生参数（surface.Value 与结构识别必须用同一套参数）
    std::vector<Point2d> native(nodeCount, Point2d{0.0, 0.0, 0});

    double uMin = std::numeric_limits<double>::infinity();
    double uMax = -uMin;
    double vMin = uMin;
    double vMax = -uMin;

    for (const RingData& ring : rings)
    {
        const std::vector<Point2d>& uv = BpxNsMeshDetail::StructureUvOf(ring);

        if (uv.size() != ring.Positions.size() || uv.size() < 3)
        {
            return Bail("ring-uv", static_cast<double>(uv.size()),
                        static_cast<double>(ring.Positions.size()));
        }

        for (const Point2d& point : uv)
        {
            if (point.source >= nodeCount)
            {
                return Bail("ring-source", static_cast<double>(point.source),
                            static_cast<double>(nodeCount));
            }

            native[point.source] = point;

            uMin = std::min(uMin, point.x);
            uMax = std::max(uMax, point.x);
            vMin = std::min(vMin, point.y);
            vMax = std::max(vMax, point.y);
        }
    }

    // 1.5 周期面：孔环的 u/v 常与外环相差整数个周期（同一张圆柱面上，孔按
    // 0 附近的参数给、外环按 1.5π~2.5π 给）。2D 上两者相距好几圈，Delaunay
    // 会把孔环整块当域外扔掉，孔就"消失"了。这里把孔环搬到离外环窗口最近的
    // 那个周期副本上，三维点一个不变。
    if (rings.size() > 1 && (surface.IsPeriodicU() || surface.IsPeriodicV()))
    {
        const std::vector<Point2d>& outerUv = BpxNsMeshDetail::StructureUvOf(rings.front());
        double ouLo = outerUv.front().x;
        double ouHi = ouLo;
        double ovLo = outerUv.front().y;
        double ovHi = ovLo;

        for (const Point2d& point : outerUv)
        {
            ouLo = std::min(ouLo, point.x);
            ouHi = std::max(ouHi, point.x);
            ovLo = std::min(ovLo, point.y);
            ovHi = std::max(ovHi, point.y);
        }

        double duLo = 0.0, duHi = 0.0, dvLo = 0.0, dvHi = 0.0;
        surface.ParameterDomain(duLo, duHi, dvLo, dvHi);

        const double periodU = surface.IsPeriodicU() ? duHi - duLo : 0.0;
        const double periodV = surface.IsPeriodicV() ? dvHi - dvLo : 0.0;

        const auto SnapInto = [](double value, double lo, double hi, double period)
        {
            if (!(period > 0.0))
                return value;

            const auto Gap = [lo, hi](double x)
            { return std::max(0.0, std::max(lo - x, x - hi)); };

            double best = value;
            double bestGap = Gap(value);

            for (int k = -4; k <= 4; ++k)
            {
                if (k == 0)
                    continue;

                const double candidate = value + k * period;

                if (Gap(candidate) < bestGap - 1e-12)
                {
                    best = candidate;
                    bestGap = Gap(candidate);
                }
            }

            return best;
        };

        for (std::size_t r = 1; r < rings.size(); ++r)
        {
            const std::vector<Point2d>& uv = BpxNsMeshDetail::StructureUvOf(rings[r]);

            for (const Point2d& point : uv)
            {
                Point2d& target = native[point.source];
                target.x = SnapInto(point.x, ouLo, ouHi, periodU);
                target.y = SnapInto(point.y, ovLo, ovHi, periodV);
            }
        }

        uMin = ouLo;
        uMax = ouHi;
        vMin = ovLo;
        vMax = ovHi;

        for (std::size_t r = 1; r < rings.size(); ++r)
        {
            const std::vector<Point2d>& uv = BpxNsMeshDetail::StructureUvOf(rings[r]);

            for (const Point2d& point : uv)
            {
                uMin = std::min(uMin, native[point.source].x);
                uMax = std::max(uMax, native[point.source].x);
                vMin = std::min(vMin, native[point.source].y);
                vMax = std::max(vMax, native[point.source].y);
            }
        }
    }

    if (!(uMax > uMin) || !(vMax > vMin))
        return Bail("uv-extent", uMax - uMin, vMax - vMin);

    // 2. 尺度：边界平均边长与三维包围盒对角线
    double hBoundary = 0.0;
    std::size_t boundaryEdges = 0;

    double xMin = std::numeric_limits<double>::infinity();
    double xMax = -xMin;
    double yMin = xMin;
    double yMax = -xMin;
    double zMin = xMin;
    double zMax = -xMin;

    for (const RingData& ring : rings)
    {
        const std::size_t count = ring.Positions.size();

        for (std::size_t i = 0; i < count; ++i)
        {
            const BpxPoint3d& a = ring.Positions[i];
            const BpxPoint3d& b = ring.Positions[(i + 1) % count];

            hBoundary += m_Math.Distance(a, b);
            ++boundaryEdges;

            xMin = std::min(xMin, a.X());
            xMax = std::max(xMax, a.X());
            yMin = std::min(yMin, a.Y());
            yMax = std::max(yMax, a.Y());
            zMin = std::min(zMin, a.Z());
            zMax = std::max(zMax, a.Z());
        }
    }

    if (boundaryEdges == 0)
        return Bail("no-boundary-edge");

    hBoundary /= static_cast<double>(boundaryEdges);

    const double diagonal = std::sqrt((xMax - xMin) * (xMax - xMin) +
                                      (yMax - yMin) * (yMax - yMin) +
                                      (zMax - zMin) * (zMax - zMin));

    if (!(diagonal > 0.0))
        return Bail("diagonal", diagonal, 0.0);

    // 3. 目标边长：曲率（弦高 / 转角）给上限，取 11×11 采样的中位数
    //
    // 逐点取样是不行的：个别采样点（接缝附近差分失败）会报出很小的上限，把
    // 整面的密度拖到最小边长。取中位数才是"整面一个目标"的合理估计。
    double targetLength = 0.0;

    {
        const double hMin = std::max(options.MinEdgeLength, 2e-3 * diagonal);
        double hMax =
            std::max(hMin, std::min(0.35 * diagonal, 2.5 * hBoundary));

        // 整件元件尺寸（BpxIncrementalMesh 按整件包围盒算）是这块零件所有面
        // 的公共密度上限：不封住它，自由曲面在曲率小的区域会按 hMax（面自身
        // 对角线的 35%）出 10mm 级的大片，而旁边的柱面条带是 3mm 一格，
        // 同一件零件上"大大小小"就是这么来的。
        if (options.TargetEdgeLength > 0.0)
            hMax = std::min(hMax, 1.5 * options.TargetEdgeLength);
        const double angleLimit =
            std::min(1.4, std::max(0.05, options.AngularDeflection));

        std::vector<double> samples;

        for (int j = 0; j <= 10; ++j)
        {
            for (int i = 0; i <= 10; ++i)
            {
                const double u = uMin + (uMax - uMin) * (i / 10.0);
                const double v = vMin + (vMax - vMin) * (j / 10.0);
                const BpxSurfaceDerivative derivative =
                    BpxSurfaceDerivativeAlgo::Evaluate(surface, u, v);

                if (!derivative.Valid || !derivative.CurvatureValid)
                    continue;

                const double curvature =
                    std::max(std::fabs(derivative.MaxAbsPrincipalCurvature()), 0.0);

                if (!(curvature > 1e-9))
                    continue;

                // 弦高：sagitta ≈ h²·κ/8；转角：h ≈ θ/κ
                const double sagitta = options.LinearDeflection > 0.0
                                           ? options.LinearDeflection
                                           : 0.25 * diagonal;

                double limit = 2.0 * std::sqrt(2.0 * sagitta / curvature);
                limit = std::min(limit, angleLimit / curvature);

                if (!std::isfinite(limit))
                    continue;

                samples.push_back(std::max(hMin, std::min(hMax, limit)));
            }
        }

        if (samples.empty())
            return Bail("target-sample");

        std::sort(samples.begin(), samples.end());
        targetLength = samples[samples.size() / 2];
    }

    // 4. 度量：把 (u,v) 拉成近似的物理长度 u*|S_u|、v*|S_v|
    //
    // 圆柱面上 u 是弧度、v 是毫米，两者直接混算会让各向异性彻底错乱。
    double medianU = 0.0;
    double medianV = 0.0;
    double scaleVariationU = 1.0;
    double scaleVariationV = 1.0;

    {
        std::vector<double> su;
        std::vector<double> sv;

        for (int j = 0; j <= 10; ++j)
        {
            for (int i = 0; i <= 10; ++i)
            {
                const double u = uMin + (uMax - uMin) * (i / 10.0);
                const double v = vMin + (vMax - vMin) * (j / 10.0);
                const BpxSurfaceDerivative derivative =
                    BpxSurfaceDerivativeAlgo::Evaluate(surface, u, v);

                if (!derivative.Valid)
                    continue;

                const double du = derivative.Du.Length();
                const double dv = derivative.Dv.Length();

                if (std::isfinite(du) && du > 0.0)
                    su.push_back(du);

                if (std::isfinite(dv) && dv > 0.0)
                    sv.push_back(dv);
            }
        }

        if (su.empty() || sv.empty())
            return Bail("scale-median", static_cast<double>(su.size()),
                        static_cast<double>(sv.size()));

        std::sort(su.begin(), su.end());
        std::sort(sv.begin(), sv.end());

        // 锥面的 |S_u| 随 v 线性变化：取中位数会按靠近锥顶的小半径定密度，
        // 到远端半径大十倍时弦高就失控。用 80 分位保证绝大多数区域够密。
        medianU = su.back();
        medianV = sv[sv.size() / 2];
        scaleVariationU = su.front() > 0.0 ? su.back() / su.front() : 1.0;
        scaleVariationV = sv.front() > 0.0 ? sv.back() / sv.front() : 1.0;
    }

    if (!(medianU > 0.0) || !(medianV > 0.0))
        return Bail("scale", medianU, medianV);

    // 4. 参数域（毫米度量）Delaunay：裁剪环节点 + 按目标边长撒的内部点
    //
    // 两步走之前失败过两次，原因都记在这里，别再回头：
    //  ① 用 pcurve 的 UV 耳切：圆柱接缝处 u 从 0 跳到 2π，环在 pcurve 空间是自交
    //     折线，耳切必然吐出重叠三角形（"孔周尖刺、竖细条"的真正来源）。
    //  ② 耳切底座 + 逐点插入：插入只把所在三角形一分三，原来那三条边原封不动留
    //     下来，跨全片的 112mm 扇骨长边永远翻不掉（翻边又因四边形非凸被拒）。
    // 所以这里直接在原生参数、毫米度量下做 Delaunay，点集只有"既有边界节点 +
    // 内部撒点"，边界节点一个都不新增，接缝的节点集合因此不会变。

    // 可展面（圆柱/直纹/锥面）在直纹方向没有曲率，按目标边长在直纹方向也铺
    // 满点只会得到一堆小三角形；这类面要的是"沿直纹拉长的条带三角形"。
    // 判据：按一个目标边长走一步，法向几乎不变的那个方向就是直纹方向，
    // 撒点间距在该方向放大 kDevelopableAspect 倍。
    double aspectU = 1.0;
    double aspectV = 1.0;
    double turnU = 0.0;
    double turnV = 0.0;

    {

        const double stepUBase = targetLength / medianU;
        const double stepVBase = targetLength / medianV;
        const double uStep = std::max((uMax - uMin) / 24.0,
                                      std::min(stepUBase, (uMax - uMin) * 0.5));
        const double vStep = std::max((vMax - vMin) / 24.0,
                                      std::min(stepVBase, (vMax - vMin) * 0.5));

        bool valid = true;

        for (int j = 0; j <= 4 && valid; ++j)
        {
            for (int i = 0; i <= 4 && valid; ++i)
            {
                const double u = uMin + (uMax - uMin) * (i / 4.0);
                const double v = vMin + (vMax - vMin) * (j / 4.0);

                const BpxSurfaceDerivative centre =
                    BpxSurfaceDerivativeAlgo::Evaluate(surface, u, v);

                if (!centre.Valid)
                {
                    valid = false;
                    break;
                }

                const double uNext = std::min(uMax, u + uStep);
                const double vNext = std::min(vMax, v + vStep);

                const BpxSurfaceDerivative alongU =
                    BpxSurfaceDerivativeAlgo::Evaluate(surface, uNext, v);

                const BpxSurfaceDerivative alongV =
                    BpxSurfaceDerivativeAlgo::Evaluate(surface, u, vNext);

                if (!alongU.Valid || !alongV.Valid)
                {
                    valid = false;
                    break;
                }

                const auto NormalTurn = [this](const BpxSurfaceDerivative& a,
                                               const BpxSurfaceDerivative& b)
                {
                    const double cosine = m_Math.Dot(a.UnitNormal, b.UnitNormal);
                    return std::acos(std::max(-1.0, std::min(1.0, cosine)));
                };

                turnU = std::max(turnU, NormalTurn(centre, alongU));
                turnV = std::max(turnV, NormalTurn(centre, alongV));
            }
        }

        if (valid)
        {
            // 只在"够长"的方向上拉伸：窄带（约 40×120 的那种环面）按 4 倍拉只剩
            // 两行，孔周围会散成放射状长条，拓扑看上去就是错的。行数够多才拉。
            const double rowsU = uStep > 0.0 ? (uMax - uMin) / uStep : 0.0;
            const double rowsV = vStep > 0.0 ? (vMax - vMin) / vStep : 0.0;

            // 只有"另一个方向的尺度沿本方向基本不变"时拉伸才是安全的：
            // 圆柱的 |S_u| 处处相同；锥面半径随 v 变化，拉长 v 会跨过半径
            // 差别很大的区域，弦高会失控。
            if (turnV <= 0.02 && turnU >= 0.10 &&
                rowsV >= RefineTuning::MinAspectRows &&
                scaleVariationU < 1.5)
            {
                aspectV = RefineTuning::Aspect;
            }
            else if (turnU <= 0.02 && turnV >= 0.10 &&
                     rowsU >= RefineTuning::MinAspectRows &&
                     scaleVariationV < 1.5)
            {
                aspectU = RefineTuning::Aspect;
            }
        }
    }

    const std::vector<Point2d>& outerRing = BpxNsMeshDetail::StructureUvOf(rings.front());
    std::vector<std::vector<Point2d>> holeRings;

    for (std::size_t r = 1; r < rings.size(); ++r)
        holeRings.push_back(BpxNsMeshDetail::StructureUvOf(rings[r]));

    // 带裁剪孔的面不拉长格距：孔环本身按弦高采样，点距大约就是"等向格距"，
    // 4:1 的长格会把孔周连成一圈放射状细长条（图 1 的观感）。等向格子 + 孔
    // 内被删掉的格子，才是图 2 那种"正交格网 + 孔处局部三角化"。
    if (!holeRings.empty())
    {
        aspectU = 1.0;
        aspectV = 1.0;

        // 带孔面：背景格网的格距必须与边界站距一致。边界站点是这张面**已经有**
        // 的点，格网比它粗时格线永远穿不过边界点，孔周与母线处就只能靠三角化
        // 硬接——这正是"面内方格和边界对不上、孔口一圈大小不一"的来源。
        // 只封住种子格距，不动弦高/转角的细化口径（那是精度契约）。
        // 只在"站距与当前格距同一档"时跟边界对齐：差得远（站距不足格距七成）
        // 说明这张面的边界本身被孔环/接缝采得很密，硬压到站距会把格网密一档
        // 半，被裁剪环切到的格子开始出薄片（complex16 端面 aspect 25 → 436）。
        const double station = GridStationLengthOf(options);

        if (std::getenv("BPX_MESH_TRACE") != nullptr)
            std::fprintf(stderr, "[refiner] target-raw=%.4f station=%.4f\n",
                         targetLength, station);

        if (station > 0.0 && targetLength > station &&
            station >= 0.7 * targetLength)
            targetLength = station;
    }

    const double stepU = targetLength * aspectU / medianU;
    const double stepV = targetLength * aspectV / medianV;

    if (!(stepU > 0.0) || !(stepV > 0.0))
        return Bail("step", stepU, stepV);

    // 走"规整格网"模式的条件：带裁剪孔、且格子在物理尺度上接近正方。
    // 只有这种面才把点撒在格线交叉点上，并在 6.2 把干净格子改成"四角 + 一条
    // 对角线"；柱面那种 4:1 的长条格仍按格心撒点交给 Delaunay（单斜线在长条
    // 格里是一排斜虚线，观感反而更差）。
    const double cellWidth = stepU * medianU;
    const double cellHeight = stepV * medianV;
    const double cellRatio =
        cellWidth > 0.0 && cellHeight > 0.0
            ? std::max(cellWidth / cellHeight, cellHeight / cellWidth)
            : 1e9;
    const bool structuredGrid = !holeRings.empty() && cellRatio <= 1.3;

    std::vector<std::array<double, 2>> scaled(native.size());

    for (std::size_t i = 0; i < native.size(); ++i)
    {
        scaled[i][0] = native[i].x * medianU;
        scaled[i][1] = native[i].y * medianV;
    }

    const double uvScale =
        std::max((uMax - uMin) * medianU, (vMax - vMin) * medianV);
    const double lengthEps = BpxNsMeshDetail::LengthEpsilon(std::max(uvScale, 1.0));
    const double areaEps = BpxNsMeshDetail::AreaEpsilon(std::max(uvScale, 1.0));

    const auto Cross2 = [](const std::array<double, 2>& a,
                           const std::array<double, 2>& b,
                           const std::array<double, 2>& c)
    {
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
    };

    std::vector<std::array<std::uint32_t, 3>> facets;

    std::size_t inserted = 0;
    std::size_t outside = 0;
    std::size_t nearBoundary = 0;

    /// (i,j) → 格点节点；0xFFFFFFFF 表示该格点被裁掉
    std::vector<std::uint32_t> lattice;

    // 4.1 播种：格心取点，剔掉落在孔里、以及贴着裁剪环的点
    {
        const double clearance = RefineTuning::SeedClearance * targetLength;
        const std::size_t maxSeeds =
            static_cast<std::size_t>(RefineTuning::MaxSeeds);
        const std::size_t cellsU =
            static_cast<std::size_t>((uMax - uMin) / stepU) + 1;
        const std::size_t cellsV =
            static_cast<std::size_t>((vMax - vMin) / stepV) + 1;

        /** 落一个格点：先判在域内、再判不贴环，然后才建节点 */
        const auto insertSeed = [&](double u, double v) -> std::uint32_t
        {
            if (inserted >= maxSeeds)
                return kInvalidNode;

            if (!BpxNsMeshDetail::PointInsideRegion(outerRing, holeRings, u, v, 0.0))
            {
                ++outside;
                return kInvalidNode;
            }

            const double pu = u * medianU;
            const double pv = v * medianV;

            for (const RingData& ring : rings)
            {
                const std::vector<Point2d>& ringUv = BpxNsMeshDetail::StructureUvOf(ring);

                for (std::size_t s = 0; s < ringUv.size(); ++s)
                {
                    const double ax = ringUv[s].x * medianU;
                    const double ay = ringUv[s].y * medianV;
                    const double bx = ringUv[(s + 1) % ringUv.size()].x * medianU;
                    const double by = ringUv[(s + 1) % ringUv.size()].y * medianV;
                    const double dx = bx - ax;
                    const double dy = by - ay;
                    const double lenSq = dx * dx + dy * dy;

                    double t = 0.0;

                    if (lenSq > 0.0)
                    {
                        t = ((pu - ax) * dx + (pv - ay) * dy) / lenSq;
                        t = std::max(0.0, std::min(1.0, t));
                    }

                    const double ex = pu - (ax + t * dx);
                    const double ey = pv - (ay + t * dy);

                    if (ex * ex + ey * ey < clearance * clearance)
                    {
                        ++nearBoundary;
                        return kInvalidNode;
                    }
                }
            }

            const BpxPoint3d position = surface.Value(u, v);

            if (!m_Math.IsFinite(position))
                return kInvalidNode;

            const std::uint32_t node =
                static_cast<std::uint32_t>(data.Mesh.Nodes().size());

            data.Mesh.Nodes().push_back(BpxMeshNode(position));

            Point2d uv;
            uv.x = u;
            uv.y = v;
            uv.source = node;
            data.NodeUV.push_back(uv);
            native.push_back(uv);

            std::array<double, 2> point;
            point[0] = u * medianU;
            point[1] = v * medianV;
            scaled.push_back(point);

            ++inserted;
            return node;
        };

        // 只在"曲率格点"上撒点，不按边界列对齐。
        //
        // 曾经对周期 u 的面做过"对齐边界列、只铺一行"的特殊处理（为了让
        // 圆柱斜切片的三角形不斜着跨两列）。这类面现在由柱/锥 u 向条带
        // （cylinder-ustrip / cone-ustrip）直接出网格，根本到不了这里；而自动
        // 判定用的是"走一个 v 步长后法向转多少度"，v 步长本身会被上限裁到整
        // 段 v 的一半，转角永远算得很小，于是一张 180mm 的自由曲面被判成"圆
        // 柱"，内部只撒一行点，Delaunay 退化成耳切扇面——外表面"大大小小"就
        // 是这么来的。
        //
        // 撒在**格线交叉点**上而不是格心：这样完全落在域内的格子四角都有节点，
        // 可以整格换成 "四角 + 一条对角线" 的规整三角（图 2 的基准格网），
        // 只有被裁剪环切到的格子才交给 Delaunay 局部处理。
        if (structuredGrid)
        {
            lattice.assign((cellsU + 1) * (cellsV + 1), kInvalidNode);

            for (std::size_t j = 0; j <= cellsV && inserted < maxSeeds; ++j)
            {
                const double v =
                    std::min(vMax, vMin + static_cast<double>(j) * stepV);

                for (std::size_t i = 0; i <= cellsU && inserted < maxSeeds; ++i)
                {
                    const double u =
                        std::min(uMax, uMin + static_cast<double>(i) * stepU);

                    lattice[j * (cellsU + 1) + i] = insertSeed(u, v);
                }
            }
        }
        else
        {
            for (std::size_t j = 0; j < cellsV && inserted < maxSeeds; ++j)
            {
                const double v = vMin + (0.5 + static_cast<double>(j)) * stepV;

                if (v >= vMax)
                    break;

                for (std::size_t i = 0; i < cellsU && inserted < maxSeeds; ++i)
                {
                    const double u = uMin + (0.5 + static_cast<double>(i)) * stepU;

                    if (u >= uMax)
                        break;

                    insertSeed(u, v);
                }
            }
        }

        // 4.1b 孔周渐变：裁剪环本身按弦高采样，点距常比格心小一两个档
        // （实测孔环 3.7mm，而柱面轴向格距 21.7mm），直接从环点连到远处格心，
        // 就是孔口一圈放射状细长条——图 1 那种"缝里全是黑线"。这里沿孔周向
        // 面内贴几圈等比放大的点：第一圈贴合环的密度，逐圈放大 1.6 倍，圈距
        // 累积到两倍格距为止，让密度平滑过渡到格心。
        const double coarseStep = std::max(stepU * medianU, stepV * medianV);

        for (const std::vector<Point2d>& hole : holeRings)
        {
            if (hole.size() < 3 || inserted >= maxSeeds)
                continue;

            for (std::size_t s = 0; s < hole.size() && inserted < maxSeeds; ++s)
            {
                const Point2d& prev = hole[(s + hole.size() - 1) % hole.size()];
                const Point2d& cur = hole[s];
                const Point2d& next = hole[(s + 1) % hole.size()];

                const double cx = cur.x * medianU;
                const double cy = cur.y * medianV;

                const auto toward = [&](const Point2d& other,
                                        double& nx,
                                        double& ny) -> double
                {
                    const double dx = (other.x - cur.x) * medianU;
                    const double dy = (other.y - cur.y) * medianV;
                    const double len = std::sqrt(dx * dx + dy * dy);

                    if (!(len > 0.0))
                    {
                        nx = 0.0;
                        ny = 0.0;
                        return 0.0;
                    }

                    nx = dx / len;
                    ny = dy / len;
                    return len;
                };

                double nxPrev = 0.0;
                double nyPrev = 0.0;
                double nxNext = 0.0;
                double nyNext = 0.0;
                const double lenPrev = toward(prev, nxPrev, nyPrev);
                const double lenNext = toward(next, nxNext, nyNext);

                // 顶点局部点距：相邻两段长度均值，没有任何一段就跳过
                const double localSeg =
                    lenPrev > 0.0 && lenNext > 0.0
                        ? 0.5 * (lenPrev + lenNext)
                        : std::max(lenPrev, lenNext);

                if (!(localSeg > 0.0))
                    continue;

                // 法向取相邻两段外法向的平均。环的走向不可靠（同一个零件的
                // 不同孔有顺时针也有逆时针，还有贴着面边界的缺口孔），不去
                // 猜符号：先按 +n 试第一个圈层，落在域外就整体翻向另一侧。
                const double ox = (-nyPrev) + (-nyNext);
                const double oy = nxPrev + nxNext;
                const double on = std::sqrt(ox * ox + oy * oy);

                if (!(on > 0.0))
                    continue;

                double dirX = ox / on;
                double dirY = oy / on;
                const bool forward =
                    BpxNsMeshDetail::PointInsideRegion(
                        outerRing, holeRings,
                        (cx + dirX * localSeg) / medianU,
                        (cy + dirY * localSeg) / medianV, 0.0);

                if (!forward)
                {
                    dirX = -dirX;
                    dirY = -dirY;
                }

                double layerStep = localSeg;
                double distance = layerStep;

                for (int layer = 0; layer < 6 && distance <= 2.5 * coarseStep; ++layer)
                {
                    insertSeed((cx + dirX * distance) / medianU,
                               (cy + dirY * distance) / medianV);

                    layerStep *= 1.6;
                    distance += layerStep;
                }
            }
        }
    }

    std::size_t pointCount = scaled.size();
    std::size_t holeNodes = 0;
    double holeMedian = 0.0;

    if (std::getenv("BPX_MESH_TRACE") != nullptr)
    {
        // 裁剪环自身的采样密度：孔周"密点 + 稀疏格心"就是细长放射条带的来源，
        // 这个数必须能和 stepU/stepV 放在一起看。
        if (!holeRings.empty())
        {
            std::vector<double> lengths;
            holeNodes = 0;

            for (const std::vector<Point2d>& ring : holeRings)
            {
                holeNodes += ring.size();

                for (std::size_t s = 0; s < ring.size(); ++s)
                {
                    const Point2d& a = ring[s];
                    const Point2d& b = ring[(s + 1) % ring.size()];
                    const double dx = (b.x - a.x) * medianU;
                    const double dy = (b.y - a.y) * medianV;
                    lengths.push_back(std::sqrt(dx * dx + dy * dy));
                }
            }

            if (!lengths.empty())
            {
                std::sort(lengths.begin(), lengths.end());
                holeMedian = lengths[lengths.size() / 2];
            }
        }

        std::fprintf(stderr,
                     "[refiner] seeds inserted=%zu outside=%zu nearBoundary=%zu "
                     "cellU=%zu cellV=%zu stepU=%.6f stepV=%.6f target=%.3f "
                     "diag=%.2f ringNodes=%zu holes=%zu holeNodes=%zu holeSeg=%.4f\n",
                     inserted, outside, nearBoundary,
                     static_cast<std::size_t>((uMax - uMin) / stepU) + 1,
                     static_cast<std::size_t>((vMax - vMin) / stepV) + 1,
                     stepU, stepV, targetLength, diagonal, native.size(),
                     holeRings.size(), holeNodes, holeMedian);
    }

    // 4.2 约束边：每条裁剪环线段都必须成为最终三角网的边
    double domainU0 = 0.0;
    double domainU1 = 1.0;
    double domainV0 = 0.0;
    double domainV1 = 1.0;
    surface.ParameterDomain(domainU0, domainU1, domainV0, domainV1);
    const double ringPeriodU =
        surface.IsPeriodicU() ? domainU1 - domainU0 : 0.0;
    const double ringPeriodV =
        surface.IsPeriodicV() ? domainV1 - domainV0 : 0.0;

    std::vector<std::array<std::uint32_t, 2>> constraints;
    std::unordered_set<std::uint64_t> locked;

    for (const RingData& ring : rings)
    {
        const std::vector<Point2d>& uv = BpxNsMeshDetail::StructureUvOf(ring);

        for (std::size_t s = 0; s < uv.size(); ++s)
        {
            const std::uint32_t a = uv[s].source;
            const std::uint32_t b = uv[(s + 1) % uv.size()].source;

if (a == b || a >= pointCount || b >= pointCount)
                continue;

            // 接缝跳变（u 从 ≈2π 跳回 0）说明这张面在 u 上周期闭合：参数域
            // Delaunay 会把接缝两侧当成相距一整圈的两块，接缝本身也会被当成
            // 一条 174mm 的约束边。这种面由参数域方格或柱/锥 u 向条带处理。
            {
                const double du = (uv[(s + 1) % uv.size()].x - uv[s].x) * medianU;
                const double dv = (uv[(s + 1) % uv.size()].y - uv[s].y) * medianV;
                const double len2d = std::sqrt(du * du + dv * dv);

                const double rawDu = uv[(s + 1) % uv.size()].x - uv[s].x;
                const double rawDv = uv[(s + 1) % uv.size()].y - uv[s].y;
                const bool fullPeriodJump =
                    (surface.IsPeriodicU() && ringPeriodU > 0.0 &&
                     std::fabs(rawDu) > 0.5 * ringPeriodU) ||
                    (surface.IsPeriodicV() && ringPeriodV > 0.0 &&
                     std::fabs(rawDv) > 0.5 * ringPeriodV);

                // 只有"整整绕了一圈"的参数跳变才是周期接缝。锥顶附近半径趋零，
                // 一点角度变化也会让 (u,v) 度量长度远大于对应 3D 距离；那种情况
                // 是奇异点而不是接缝，误判后会退回耳切，留下横跨锥面的长弦。
                if (len2d > 1e-9 && fullPeriodJump &&
                    m_Math.Distance(
                        ring.Positions[s],
                        ring.Positions[(s + 1) % uv.size()]) < 0.5 * len2d)
                    return Bail("periodic-ring");
            }

            constraints.push_back({a, b});
            locked.insert(m_Keys.UndirectedEdge(a, b));
        }
    }

    // 长直边界段需要在面内补密度，但**不能动边界节点**：采样器只给直边两个
    // 端点，两侧面共享这两个点；本面私自插中点就会让邻面看到 T-junction。
    // 改为在段内侧撒偏移格心的内部 Steiner 点，由 Delaunay 去吸收长条三角形。
    if (!options.AllowBoundaryRefine)
    {
        std::vector<Point2d> seedOuter;
        std::vector<std::vector<Point2d>> seedHoles;

        if (!rings.empty())
        {
            const std::vector<Point2d>& outerUv = BpxNsMeshDetail::StructureUvOf(rings.front());
            seedOuter.assign(outerUv.begin(), outerUv.end());

            for (std::size_t r = 1; r < rings.size(); ++r)
                seedHoles.push_back(BpxNsMeshDetail::StructureUvOf(rings[r]));
        }

        const double offset = std::max(0.25 * targetLength, 1e-6);
        std::size_t interiorSeeds = 0;

        for (const RingData& ring : rings)
        {
            const std::vector<Point2d>& uv = BpxNsMeshDetail::StructureUvOf(ring);
            const std::size_t count = uv.size();

            for (std::size_t s = 0; s < count; ++s)
            {
                const Point2d& a = uv[s];
                const Point2d& b = uv[(s + 1) % count];

                if (a.source >= native.size() || b.source >= native.size())
                    continue;

                const BpxPoint3d& pa = ring.Positions[s];
                const BpxPoint3d& pb = ring.Positions[(s + 1) % count];
                const double length = m_Math.Distance(pa, pb);

                // 壳网格里边界节点被冻结，内侧种子用更低的阈值才能抵消
                // 长直边造成的细长三角形；单面插点仍用 EdgeSplitFactor。
                if (!(length > targetLength))
                    continue;

                const std::size_t parts = static_cast<std::size_t>(
                    std::min(RefineTuning::MaxEdgeParts,
                             std::ceil(length / targetLength)));

                if (parts < 2)
                    continue;

                const double dx = (native[b.source].x - native[a.source].x) *
                                  medianU;
                const double dy = (native[b.source].y - native[a.source].y) *
                                  medianV;
                const double metric = std::sqrt(dx * dx + dy * dy);

                if (!(metric > 0.0))
                    continue;

                const double nx = -dy / metric;
                const double ny = dx / metric;

                for (std::size_t k = 1; k < parts; ++k)
                {
                    const double t = static_cast<double>(k) /
                                     static_cast<double>(parts);
                    const double u = a.x + t * (b.x - a.x);
                    const double v = a.y + t * (b.y - a.y);

                    Point2d candidate;
                    bool inside = false;

                    for (int side : {1, -1})
                    {
                        const double du = side * nx * offset / medianU;
                        const double dv = side * ny * offset / medianV;
                        const double cu = u + du;
                        const double cv = v + dv;

                        if (!BpxNsMeshDetail::PointInsideRegion(seedOuter, seedHoles,
                                                       cu, cv, 0.0))
                            continue;

                        candidate = Point2d{cu, cv, 0};
                        inside = true;
                        break;
                    }

                    if (!inside)
                        continue;

                    const BpxPoint3d position = surface.Value(candidate.x,
                                                              candidate.y);

                    if (!m_Math.IsFinite(position))
                        continue;

                    candidate.source =
                        static_cast<std::uint32_t>(data.Mesh.Nodes().size());
                    data.Mesh.Nodes().push_back(BpxMeshNode(position));
                    data.NodeUV.push_back(candidate);
                    native.push_back(candidate);
                    scaled.push_back({candidate.x * medianU,
                                      candidate.y * medianV});
                    ++interiorSeeds;
                }
            }
        }

        pointCount = scaled.size();
    }
    else
    {
        // 单面网格（无相邻面共享边）可以按原规则在长直边上插点，恢复
        // 直边附近的三角形密度；此时不存在接缝 T-junction 风险。
        const auto SplitSegment = [&](const Point2d& a, const BpxPoint3d& pa,
                                      const Point2d& b, const BpxPoint3d& pb)
        {
            const double length = m_Math.Distance(pa, pb);

            if (!(length > RefineTuning::EdgeSplitFactor * targetLength))
                return std::size_t{0};

            const double au = native[a.source].x;
            const double av = native[a.source].y;
            const double bu = native[b.source].x;
            const double bv = native[b.source].y;

            const BpxPoint3d chordMid(0.5 * (pa.X() + pb.X()),
                                      0.5 * (pa.Y() + pb.Y()),
                                      0.5 * (pa.Z() + pb.Z()));

            double mu = 0.5 * (au + bu);
            double mv = 0.5 * (av + bv);

            if (!surface.Project(chordMid, mu, mv))
                return std::size_t{0};

            const BpxPoint3d projected = surface.Value(mu, mv);

            if (!m_Math.IsFinite(projected) ||
                m_Math.Distance(projected, chordMid) >
                    RefineTuning::StraightChordTolerance * length)
            {
                return std::size_t{0};
            }

            const std::size_t parts = static_cast<std::size_t>(
                std::min(RefineTuning::MaxEdgeParts,
                         std::ceil(length / targetLength)));

            if (parts < 2)
                return std::size_t{0};

            std::vector<Point2d> chain;
            std::vector<BpxPoint3d> positions;

            chain.reserve(parts - 1);
            positions.reserve(parts - 1);

            for (std::size_t k = 1; k < parts; ++k)
            {
                const double t = static_cast<double>(k) /
                                 static_cast<double>(parts);
                const double u = au + t * (bu - au);
                const double v = av + t * (bv - av);

                const BpxPoint3d position = surface.Value(u, v);

                if (!m_Math.IsFinite(position))
                    return std::size_t{0};

                Point2d point;
                point.x = u;
                point.y = v;
                chain.push_back(point);
                positions.push_back(position);
            }

            for (std::size_t k = 0; k < chain.size(); ++k)
            {
                chain[k].source =
                    static_cast<std::uint32_t>(data.Mesh.Nodes().size());

                data.Mesh.Nodes().push_back(BpxMeshNode(positions[k]));
                data.NodeUV.push_back(chain[k]);
                native.push_back(chain[k]);
                scaled.push_back({chain[k].x * medianU, chain[k].y * medianV});
            }

            locked.erase(m_Keys.UndirectedEdge(a.source, b.source));

            constraints.erase(
                std::remove_if(constraints.begin(), constraints.end(),
                               [&](const std::array<std::uint32_t, 2>& edge)
                               {
                                   return (edge[0] == a.source &&
                                           edge[1] == b.source) ||
                                          (edge[0] == b.source &&
                                           edge[1] == a.source);
                               }),
                constraints.end());

            std::uint32_t previous = a.source;

            for (const Point2d& point : chain)
            {
                constraints.push_back({previous, point.source});
                locked.insert(m_Keys.UndirectedEdge(previous, point.source));
                previous = point.source;
            }

            constraints.push_back({previous, b.source});
            locked.insert(m_Keys.UndirectedEdge(previous, b.source));

            return chain.size();
        };

        std::size_t splitNodes = 0;

        for (const RingData& ring : rings)
        {
            const std::vector<Point2d>& uv = BpxNsMeshDetail::StructureUvOf(ring);
            const std::size_t count = uv.size();

            for (std::size_t s = 0; s < count; ++s)
            {
                splitNodes += SplitSegment(uv[s], ring.Positions[s],
                                           uv[(s + 1) % count],
                                           ring.Positions[(s + 1) % count]);
            }
        }

        pointCount = scaled.size();
    }

    if (constraints.size() < 3)
        return Bail("constraints", static_cast<double>(constraints.size()));

    // 4.3 Bowyer–Watson Delaunay（共圆退化按"严格在圆内"处理，天然合法）
    std::vector<std::array<std::uint32_t, 3>> tris;

    {
        double xLow = scaled[0][0];
        double xHigh = scaled[0][0];
        double yLow = scaled[0][1];
        double yHigh = scaled[0][1];

        for (const auto& p : scaled)
        {
            xLow = std::min(xLow, p[0]);
            xHigh = std::max(xHigh, p[0]);
            yLow = std::min(yLow, p[1]);
            yHigh = std::max(yHigh, p[1]);
        }

        const double span = std::max(xHigh - xLow, yHigh - yLow);
        const double margin = 20.0 * (span > 0.0 ? span : 1.0);
        const double cx = 0.5 * (xLow + xHigh);
        const double cy = 0.5 * (yLow + yHigh);

        std::vector<std::array<double, 2>> pts = scaled;

        pts.push_back({cx - margin, cy - margin});
        pts.push_back({cx + margin, cy - margin});
        pts.push_back({cx, cy + margin});

        const auto Orient2 = [&](std::uint32_t a, std::uint32_t b,
                                 std::uint32_t c)
        {
            return (pts[b][0] - pts[a][0]) * (pts[c][1] - pts[a][1]) -
                   (pts[b][1] - pts[a][1]) * (pts[c][0] - pts[a][0]);
        };

        const auto InCircumcircle = [&](std::uint32_t a, std::uint32_t b,
                                        std::uint32_t c, std::uint32_t p)
        {
            const double ax = pts[a][0] - pts[p][0];
            const double ay = pts[a][1] - pts[p][1];
            const double bx = pts[b][0] - pts[p][0];
            const double by = pts[b][1] - pts[p][1];
            const double cx2 = pts[c][0] - pts[p][0];
            const double cy2 = pts[c][1] - pts[p][1];

            const double det =
                (ax * ax + ay * ay) * (bx * cy2 - cx2 * by) -
                (bx * bx + by * by) * (ax * cy2 - cx2 * ay) +
                (cx2 * cx2 + cy2 * cy2) * (ax * by - bx * ay);

            return det > 0.0;
        };

        tris.push_back({static_cast<std::uint32_t>(pointCount),
                        static_cast<std::uint32_t>(pointCount + 1),
                        static_cast<std::uint32_t>(pointCount + 2)});

        std::unordered_map<std::uint64_t, int> use;
        std::vector<std::uint64_t> keys;

        for (std::uint32_t i = 0; i < pointCount; ++i)
        {
            std::vector<std::array<std::uint32_t, 3>> kept;
            use.clear();
            keys.clear();

            for (const auto& t : tris)
            {
                if (!InCircumcircle(t[0], t[1], t[2], i))
                {
                    kept.push_back(t);
                    continue;
                }

                for (int k = 0; k < 3; ++k)
                {
                    const std::uint64_t key = m_Keys.UndirectedEdge(t[k], t[(k + 1) % 3]);
                    auto entry = use.find(key);

                    if (entry == use.end())
                    {
                        use[key] = 1;
                        keys.push_back(key);
                    }
                    else
                    {
                        ++entry->second;
                    }
                }
            }

            tris.swap(kept);

            for (const std::uint64_t key : keys)
            {
                if (use[key] != 1)
                    continue;

                const std::uint32_t a =
                    static_cast<std::uint32_t>(key >> 32);
                const std::uint32_t b =
                    static_cast<std::uint32_t>(key & 0xFFFFFFFFull);
                const double orient = Orient2(a, b, i);

                if (orient > 0.0)
                    tris.push_back({a, b, i});
                else if (orient < 0.0)
                    tris.push_back({b, a, i});
            }
        }

    }

    // 4.4 约束恢复：裁剪环线段不在三角网里，就把 cavity 沿该线段劈开重三角化
    //
    // 只用已有顶点，不往边界上加新点：cavity 是以该线段为内对角线的简单多边形，
    // 沿线段切成两块各自耳切，线段于是成为真正的边。
    {
        const auto HasEdge = [&](std::uint32_t a, std::uint32_t b)
        {
            const std::uint64_t key = m_Keys.UndirectedEdge(a, b);

            for (const auto& t : tris)
            {
                for (int k = 0; k < 3; ++k)
                {
                    if (m_Keys.UndirectedEdge(t[k], t[(k + 1) % 3]) == key)
                        return true;
                }
            }

            return false;
        };

        const auto CrossesTriangle = [&](std::uint32_t a, std::uint32_t b,
                                         const std::array<std::uint32_t, 3>& t)
        {
            const double px = scaled[a][0];
            const double py = scaled[a][1];
            const double qx = scaled[b][0];
            const double qy = scaled[b][1];

            double low = 0.0;
            double high = 1.0;

            for (int k = 0; k < 3; ++k)
            {
                const std::array<double, 2>& v0 = scaled[t[k]];
                const std::array<double, 2>& v1 = scaled[t[(k + 1) % 3]];
                const std::array<double, 2>& v2 = scaled[t[(k + 2) % 3]];
                const double orient = Cross2(v0, v1, v2);
                const double side = orient > 0.0 ? 1.0 : -1.0;

                const double da =
                    (v1[0] - v0[0]) * (py - v0[1]) - (v1[1] - v0[1]) * (px - v0[0]);
                const double db =
                    (v1[0] - v0[0]) * (qy - v0[1]) - (v1[1] - v0[1]) * (qx - v0[0]);
                const double e0 = da * side;
                const double e1 = db * side;
                const double delta = e1 - e0;

                if (std::fabs(delta) < 1e-18)
                {
                    if (e0 <= 0.0)
                        return false;

                    continue;
                }

                const double cross = -e0 / delta;

                if (delta > 0.0)
                    low = std::max(low, cross);
                else
                    high = std::min(high, cross);

                if (high - low <= 1e-9)
                    return false;
            }

            return high - low > 1e-9;
        };

        const auto PolygonArea = [&](const std::vector<std::uint32_t>& poly)
        {
            double area = 0.0;

            for (std::size_t i = 0; i < poly.size(); ++i)
            {
                const std::array<double, 2>& p = scaled[poly[i]];
                const std::array<double, 2>& q = scaled[poly[(i + 1) % poly.size()]];
                area += p[0] * q[1] - q[0] * p[1];
            }

            return 0.5 * area;
        };

        const auto AppendEarClip = [&](std::vector<std::uint32_t> poly)
        {
            if (poly.size() < 3)
                return false;

            if (PolygonArea(poly) < 0.0)
                std::reverse(poly.begin(), poly.end());

            std::vector<Point2d> loop;
            loop.reserve(poly.size());

            for (const std::uint32_t v : poly)
            {
                Point2d point;
                point.x = scaled[v][0];
                point.y = scaled[v][1];
                point.source = v;
                loop.push_back(point);
            }

            const std::vector<std::vector<Point2d>> noHoles;
            std::vector<std::uint32_t> indices;
            std::vector<Point2d> merged;

            if (BpxNsMeshDetail::TriangulateRegion2d(loop, noHoles, lengthEps, areaEps,
                                            indices, &merged) != BpxMeshStatus::Ok)
                return false;

            for (std::size_t i = 0; i + 2 < indices.size(); i += 3)
            {
                std::array<std::uint32_t, 3> tri = {merged[indices[i]].source,
                                                    merged[indices[i + 1]].source,
                                                    merged[indices[i + 2]].source};

                if (Cross2(scaled[tri[0]], scaled[tri[1]], scaled[tri[2]]) < 0.0)
                    std::swap(tri[1], tri[2]);

                tris.push_back(tri);
            }

            return true;
        };

        std::size_t recovered = 0;
        std::size_t failed = 0;

        for (int pass = 0; pass < 3; ++pass)
        {
            recovered = 0;
            failed = 0;

            for (const auto& c : constraints)
            {
                const std::uint32_t a = c[0];
                const std::uint32_t b = c[1];

                if (HasEdge(a, b))
                    continue;

                std::vector<std::array<std::uint32_t, 3>> cavity;
                std::vector<char> removed(tris.size(), 0);

                for (std::size_t t = 0; t < tris.size(); ++t)
                {
                    // 超级三角形的顶点不在 scaled 里（只有 pointCount 个真实点），
                    // 拿它们去读 scaled 是越界的。这类面一定在真实点集凸包之外，
                    // 属于域外，4.5 会整片删掉，这里直接跳过。
                    if (tris[t][0] >= pointCount || tris[t][1] >= pointCount ||
                        tris[t][2] >= pointCount)
                        continue;

                    if (!CrossesTriangle(a, b, tris[t]))
                        continue;

                    cavity.push_back(tris[t]);
                    removed[t] = 1;
                }

                if (cavity.empty())
                {
                    ++failed;
                    continue;
                }

                std::vector<std::array<std::uint32_t, 3>> remaining;
                remaining.reserve(tris.size());

                for (std::size_t t = 0; t < tris.size(); ++t)
                {
                    if (!removed[t])
                        remaining.push_back(tris[t]);
                }

                tris.swap(remaining);

                // cavity 的有向边界边
                std::unordered_map<std::uint64_t, int> directed;

                for (const auto& t : cavity)
                {
                    for (int k = 0; k < 3; ++k)
                    {
                        const std::uint32_t u0 = t[k];
                        const std::uint32_t u1 = t[(k + 1) % 3];
                        directed[(static_cast<std::uint64_t>(u0) << 32) | u1] += 1;
                    }
                }

                std::unordered_map<std::uint32_t, std::uint32_t> next;

                for (const auto& entry : directed)
                {
                    if (entry.second != 1)
                        continue;

                    const std::uint32_t u0 = static_cast<std::uint32_t>(entry.first >> 32);
                    const std::uint32_t u1 = static_cast<std::uint32_t>(entry.first & 0xFFFFFFFFull);
                    const std::uint64_t reverseKey =
                        (static_cast<std::uint64_t>(u1) << 32) | u0;

                    if (directed.find(reverseKey) != directed.end())
                        continue;

                    next[u0] = u1;
                }

                if (next.empty())
                {
                    ++failed;
                    continue;
                }

                // 从 a 沿边界走到 b，剩下的那段就是另一条链
                std::vector<std::uint32_t> chain;

                if (next.find(a) == next.end())
                {
                    ++failed;
                    continue;
                }

                std::uint32_t walk = a;
                std::size_t guard = 0;

                do
                {
                    chain.push_back(walk);

                    auto step = next.find(walk);

                    if (step == next.end())
                        break;

                    walk = step->second;
                    ++guard;
                } while (walk != a && walk != b && guard < next.size() + 2);

                if (walk != b)
                {
                    ++failed;
                    continue;
                }

                chain.push_back(b);

                std::vector<std::uint32_t> first = chain;

                // 反向走另一条链 b → … → a
                std::vector<std::uint32_t> second;
                {
                    std::uint32_t cursor = b;
                    std::size_t steps = 0;

                    do
                    {
                        second.push_back(cursor);

                        auto step = next.find(cursor);

                        if (step == next.end())
                            break;

                        cursor = step->second;
                        ++steps;
                    } while (cursor != a && steps < next.size() + 2);

                    second.push_back(a);
                }

                if (first.size() < 3 || second.size() < 3)
                {
                    ++failed;
                    continue;
                }

                if (!AppendEarClip(first) || !AppendEarClip(second))
                {
                    ++failed;
                    continue;
                }

                ++recovered;
            }

            if (failed == 0)
                break;
        }

    }

    // 4.5 剔除域外：从超级三角形出发做一次不跨约束边的洪泛
    //
    // 不能用"质心是否在裁剪区域内"来筛：薄带区的三角形质心可能落在域外半毫米，
    // 一筛就把边界边一起删掉，接缝就脱开了。洪泛只会穿过非约束边，约束环就是
    // 一堵墙，孔的里侧自然被圈成"外部"。
    {
        std::unordered_map<std::uint64_t, std::vector<std::uint32_t>> edgeOwner;

        for (std::size_t t = 0; t < tris.size(); ++t)
        {
            for (int k = 0; k < 3; ++k)
            {
                edgeOwner[m_Keys.UndirectedEdge(tris[t][k], tris[t][(k + 1) % 3])]
                    .push_back(static_cast<std::uint32_t>(t));
            }
        }

        std::vector<char> outsideMark(tris.size(), 0);
        std::vector<std::uint32_t> stack;

        for (std::size_t t = 0; t < tris.size(); ++t)
        {
            if (tris[t][0] >= pointCount || tris[t][1] >= pointCount ||
                tris[t][2] >= pointCount)
            {
                outsideMark[t] = 1;
                stack.push_back(static_cast<std::uint32_t>(t));
            }
        }

        while (!stack.empty())
        {
            const std::uint32_t t = stack.back();
            stack.pop_back();

            for (int k = 0; k < 3; ++k)
            {
                const std::uint64_t key =
                    m_Keys.UndirectedEdge(tris[t][k], tris[t][(k + 1) % 3]);

                if (locked.find(key) != locked.end())
                    continue;

                const auto owner = edgeOwner.find(key);

                if (owner == edgeOwner.end())
                    continue;

                for (const std::uint32_t other : owner->second)
                {
                    if (outsideMark[other] != 0)
                        continue;

                    outsideMark[other] = 1;
                    stack.push_back(other);
                }
            }
        }

        facets.clear();

        for (std::size_t t = 0; t < tris.size(); ++t)
        {
            if (outsideMark[t] == 0)
                facets.push_back(tris[t]);
        }
    }

    if (facets.empty())
        return Bail("delaunay-empty");

// 4.6 Delaunay 翻边：改善形状，约束边锁住不动
    {
        const auto ThirdOf = [](const std::array<std::uint32_t, 3>& tri,
                                std::uint32_t x, std::uint32_t y)
        {
            for (int k = 0; k < 3; ++k)
            {
                if (tri[k] != x && tri[k] != y)
                    return tri[k];
            }

            return kInvalidNode;
        };

        const auto InCircle = [&](std::uint32_t a, std::uint32_t b,
                                  std::uint32_t c, std::uint32_t p)
        {
            const double ax = scaled[a][0] - scaled[p][0];
            const double ay = scaled[a][1] - scaled[p][1];
            const double bx = scaled[b][0] - scaled[p][0];
            const double by = scaled[b][1] - scaled[p][1];
            const double cx2 = scaled[c][0] - scaled[p][0];
            const double cy2 = scaled[c][1] - scaled[p][1];

            const double det =
                (ax * ax + ay * ay) * (bx * cy2 - cx2 * by) -
                (bx * bx + by * by) * (ax * cy2 - cx2 * ay) +
                (cx2 * cx2 + cy2 * cy2) * (ax * by - bx * ay);

            return det > 0.0;
        };

        for (int round = 0; round < 8; ++round)
        {
            std::unordered_map<std::uint64_t, std::vector<std::uint32_t>> map;

            for (std::size_t t = 0; t < facets.size(); ++t)
            {
                for (int k = 0; k < 3; ++k)
                {
                    map[m_Keys.UndirectedEdge(facets[t][k], facets[t][(k + 1) % 3])]
                        .push_back(static_cast<std::uint32_t>(t));
                }
            }

            bool changed = false;

            for (const auto& entry : map)
            {
                if (entry.second.size() != 2)
                    continue;

                if (locked.find(entry.first) != locked.end())
                    continue;

                const std::uint32_t t0 = entry.second[0];
                const std::uint32_t t1 = entry.second[1];
                const std::uint32_t a = static_cast<std::uint32_t>(entry.first >> 32);
                const std::uint32_t b = static_cast<std::uint32_t>(entry.first & 0xFFFFFFFFull);

                std::uint32_t x = kInvalidNode;
                std::uint32_t y = kInvalidNode;

                for (int k = 0; k < 3; ++k)
                {
                    const std::uint32_t p = facets[t0][k];
                    const std::uint32_t q = facets[t0][(k + 1) % 3];

                    if ((p == a && q == b) || (p == b && q == a))
                    {
                        x = p;
                        y = q;
                        break;
                    }
                }

                if (x == kInvalidNode)
                    continue;

                bool shared = false;

                for (int k = 0; k < 3; ++k)
                {
                    if (facets[t1][k] == y && facets[t1][(k + 1) % 3] == x)
                        shared = true;
                }

                if (!shared)
                    continue;

                const std::uint32_t c1 = ThirdOf(facets[t0], x, y);
                const std::uint32_t c2 = ThirdOf(facets[t1], x, y);

                if (c1 == kInvalidNode || c2 == kInvalidNode || c1 == c2)
                    continue;

                const double s1 = Cross2(scaled[x], scaled[y], scaled[c1]);
                const double s2 = Cross2(scaled[x], scaled[y], scaled[c2]);

                if (s1 * s2 >= 0.0)
                    continue;

                const double u1 = Cross2(scaled[c1], scaled[c2], scaled[x]);
                const double u2 = Cross2(scaled[c1], scaled[c2], scaled[y]);

                if (u1 * u2 >= 0.0)
                    continue;

                if (!InCircle(x, y, c1, c2))
                    continue;

                facets[t0] = {c1, x, c2};
                facets[t1] = {c1, c2, y};

                changed = true;
            }

            if (!changed)
                break;
        }
    }

    // 4.65 挖孔：孔环既不能"缺边"，也不能"被填平"。洪泛只能删掉从超级三角形
    // 够得到的区域，孔内部是一块不连通的封闭腔，会被留下来当域内——孔上就盖
    // 了一层膜。这里改成从孔环内部**点**出发做一次不跨约束边的洪泛，把孔里那
    // 一间三角形整间删掉：即使孔环边已经成了内部边也能正确挖开。
    if (!holeRings.empty())
    {
        std::unordered_map<std::uint64_t, std::vector<std::uint32_t>> edgeOwner;

        for (std::size_t t = 0; t < facets.size(); ++t)
        {
            for (int k = 0; k < 3; ++k)
                edgeOwner[m_Keys.UndirectedEdge(facets[t][k], facets[t][(k + 1) % 3])]
                    .push_back(static_cast<std::uint32_t>(t));
        }

        std::vector<char> inHole(facets.size(), 0);

        const auto PointInTriangle2d = [&](std::size_t f, double u, double v)
        {
            const double ux = scaled[facets[f][0]][0];
            const double uy = scaled[facets[f][0]][1];
            const double vx = scaled[facets[f][1]][0];
            const double vy = scaled[facets[f][1]][1];
            const double wx = scaled[facets[f][2]][0];
            const double wy = scaled[facets[f][2]][1];

            const auto Cross2d = [](double ax, double ay, double bx, double by)
            { return ax * by - ay * bx; };

            const double area = Cross2d(vx - ux, vy - uy, wx - ux, wy - uy);

            if (std::fabs(area) < 1e-12)
                return false;

            const double a = Cross2d(vx - u, vy - v, wx - u, wy - v) / area;
            const double b = Cross2d(wx - u, wy - v, ux - u, uy - v) / area;
            const double c = 1.0 - a - b;

            return a > 0.0 && b > 0.0 && c > 0.0;
        };

        std::size_t dug = 0;

        for (const auto& hole : holeRings)
        {
            double cu = 0.0;
            double cv = 0.0;

            for (const Point2d& point : hole)
            {
                cu += native[point.source].x * medianU;
                cv += native[point.source].y * medianV;
            }

            cu /= static_cast<double>(hole.size());
            cv /= static_cast<double>(hole.size());

            std::size_t seedFacet = facets.size();

            for (std::size_t f = 0; f < facets.size(); ++f)
            {
                if (inHole[f] != 0)
                    continue;

                if (PointInTriangle2d(f, cu, cv))
                {
                    seedFacet = f;
                    break;
                }
            }

            if (seedFacet >= facets.size())
                continue;

            std::vector<std::uint32_t> stack{static_cast<std::uint32_t>(seedFacet)};
            inHole[seedFacet] = 1;

            while (!stack.empty())
            {
                const std::uint32_t f = stack.back();
                stack.pop_back();
                ++dug;

                for (int k = 0; k < 3; ++k)
                {
                    const std::uint64_t key =
                        m_Keys.UndirectedEdge(facets[f][k], facets[f][(k + 1) % 3]);

                    if (locked.find(key) != locked.end())
                        continue;

                    const auto owner = edgeOwner.find(key);

                    if (owner == edgeOwner.end())
                        continue;

                    for (const std::uint32_t other : owner->second)
                    {
                        if (inHole[other] != 0)
                            continue;

                        inHole[other] = 1;
                        stack.push_back(other);
                    }
                }
            }
        }

        if (dug > 0)
        {
            std::vector<std::array<std::uint32_t, 3>> kept;
            kept.reserve(facets.size() - dug);

            for (std::size_t f = 0; f < facets.size(); ++f)
            {
                if (inHole[f] == 0)
                    kept.push_back(facets[f]);
            }

            facets.swap(kept);
        }
    }
// 4.7 收尾校验：环线段必须**恰好**挂在一个三角形上，也就是真的落在域边界上。
// 只统计"存在"不够——孔被膜盖住时线段仍留在三角网里，只是变成内部边（价 2），
// 这种网格等于把孔封上了。缺失和价 2 都整段回退，交给耳切兜底。
    {
        std::unordered_map<std::uint64_t, std::size_t> valence;

        for (const auto& t : facets)
        {
            for (int k = 0; k < 3; ++k)
                ++valence[m_Keys.UndirectedEdge(t[k], t[(k + 1) % 3])];
        }

        std::size_t missing = 0;
        std::size_t sealed = 0;

        for (const auto& c : constraints)
        {
            const auto entry = valence.find(m_Keys.UndirectedEdge(c[0], c[1]));

            if (entry == valence.end())
                ++missing;
            else if (entry->second != 1)
                ++sealed;
        }

        if (missing > 0 || sealed > 0)
            return Bail("constraint-missing", static_cast<double>(missing),
                        static_cast<double>(sealed));
    }
// 6.1 整片朝向：用三维几何法向与曲面法向的点积之和定符号
    //
    // 参数域的绕向与三维朝向的关系取决于参数化的手性，只能整体统一，不能
    // 逐三角形按各自法向翻——逐三角形翻会在接缝处把半边翻反，叠出同向重边。
    {
        double orientationSum = 0.0;

        for (const auto& facet : facets)
        {
            const BpxVector3d geometric = m_Math.Cross(
                m_Math.Difference(data.Mesh.Nodes()[facet[0]].Point(),
                                   data.Mesh.Nodes()[facet[1]].Point()),
                m_Math.Difference(data.Mesh.Nodes()[facet[0]].Point(),
                                   data.Mesh.Nodes()[facet[2]].Point()));

            const double u = (native[facet[0]].x + native[facet[1]].x +
                              native[facet[2]].x) / 3.0;
            const double v = (native[facet[0]].y + native[facet[1]].y +
                              native[facet[2]].y) / 3.0;
            const BpxVector3d local = m_Math.NormalizedOrZero(face.Normal(u, v));

            orientationSum += m_Math.Dot(geometric, local);
        }

        if (orientationSum < 0.0)
        {
            for (auto& facet : facets)
                std::swap(facet[1], facet[2]);
        }
    }

    // 6.2 结构化覆盖：四角都有节点、且没有任何裁剪环进入的格子，改写成
    // "四角 + 一条固定对角线"的两个三角形。
    //
    // Delaunay 在等向点阵上会给出两种对角线交替的桁架观感（"大大小小"的
    // 另一半来源），而图 2 的基准格网是每格一条同向斜线；被环切到的格子保持
    // Delaunay 结果，孔周就自然成为局部三角化。只有格内三角形全部由该格四角
    // 组成、且没有跨格三角形压进来时才改写，否则留给 Delaunay 原样处理。
    {
        const std::size_t cellsU =
            static_cast<std::size_t>((uMax - uMin) / stepU) + 1;
        const std::size_t cellsV =
            static_cast<std::size_t>((vMax - vMin) / stepV) + 1;
        const std::size_t width = cellsU + 1;

        if (structuredGrid && lattice.size() == width * (cellsV + 1))
        {
            // Liang–Barsky：线段是否与格矩形相交（含端点落在矩形内）
            const auto SegmentHitsRect = [&](double ax, double ay,
                                             double bx, double by,
                                             double u0, double v0,
                                             double u1, double v1) -> bool
            {
                const double dx = bx - ax;
                const double dy = by - ay;
                double t0 = 0.0;
                double t1 = 1.0;
                const double p[4] = {-dx, dx, -dy, dy};
                const double q[4] = {ax - u0, u1 - ax, ay - v0, v1 - ay};

                for (int k = 0; k < 4; ++k)
                {
                    if (p[k] == 0.0)
                    {
                        if (q[k] < 0.0)
                            return false;

                        continue;
                    }

                    const double r = q[k] / p[k];

                    if (p[k] < 0.0)
                        t0 = std::max(t0, r);
                    else
                        t1 = std::min(t1, r);

                    if (t0 > t1)
                        return false;
                }

                return true;
            };

            const std::size_t original = facets.size();
            std::vector<char> drop(original, 0);
            std::size_t rewritten = 0;

            for (std::size_t j = 0; j < cellsV; ++j)
            {
                for (std::size_t i = 0; i < cellsU; ++i)
                {
                    const std::uint32_t a = lattice[j * width + i];
                    const std::uint32_t b = lattice[j * width + i + 1];
                    const std::uint32_t c = lattice[(j + 1) * width + i + 1];
                    const std::uint32_t d = lattice[(j + 1) * width + i];

                    if (a == kInvalidNode || b == kInvalidNode ||
                        c == kInvalidNode || d == kInvalidNode)
                        continue;

                    const double u0 = uMin + static_cast<double>(i) * stepU;
                    const double u1 = u0 + stepU;
                    const double v0 = vMin + static_cast<double>(j) * stepV;
                    const double v1 = v0 + stepV;
                    const double pad = 1e-9 * (stepU + stepV + 1.0);

                    // 环只要碰到格子就交给 Delaunay
                    bool touched = false;

                    for (const RingData& ring : rings)
                    {
                        const std::vector<Point2d>& uv = BpxNsMeshDetail::StructureUvOf(ring);
                        const std::size_t count = uv.size();

                        for (std::size_t s = 0; s < count && !touched; ++s)
                        {
                            const Point2d& p = uv[s];
                            const Point2d& r = uv[(s + 1) % count];

                            if (SegmentHitsRect(p.x, p.y, r.x, r.y,
                                                u0 - pad, v0 - pad,
                                                u1 + pad, v1 + pad))
                                touched = true;
                        }

                        if (touched)
                            break;
                    }

                    if (touched)
                        continue;

                    const auto InCell = [&](std::uint32_t node) -> bool
                    {
                        return node == a || node == b || node == c || node == d;
                    };

                    std::vector<std::size_t> victims;
                    bool conflict = false;

                    for (std::size_t t = 0; t < original && !conflict; ++t)
                    {
                        if (drop[t] != 0)
                            continue;

                        const auto& facet = facets[t];
                        const std::size_t inside = (InCell(facet[0]) ? 1u : 0u) +
                                                   (InCell(facet[1]) ? 1u : 0u) +
                                                   (InCell(facet[2]) ? 1u : 0u);

                        if (inside == 3)
                        {
                            victims.push_back(t);
                            continue;
                        }

                        // 有一条边（或整个三角形）压进格内就不能改写
                        for (int k = 0; k < 3; ++k)
                        {
                            const Point2d& p = native[facet[k]];
                            const Point2d& r = native[facet[(k + 1) % 3]];

                            if (SegmentHitsRect(p.x, p.y, r.x, r.y,
                                                u0 + pad, v0 + pad,
                                                u1 - pad, v1 - pad))
                            {
                                conflict = true;
                                break;
                            }
                        }
                    }

                    if (conflict || victims.size() != 2)
                        continue;

                    for (std::size_t v : victims)
                        drop[v] = 1;

                    for (const auto& tri : {std::array<std::uint32_t, 3>{a, b, c},
                                            std::array<std::uint32_t, 3>{a, c, d}})
                    {
                        const double mu = (native[tri[0]].x + native[tri[1]].x +
                                           native[tri[2]].x) / 3.0;
                        const double mv = (native[tri[0]].y + native[tri[1]].y +
                                           native[tri[2]].y) / 3.0;
                        const BpxVector3d geometric = m_Math.Cross(
                            m_Math.Difference(data.Mesh.Nodes()[tri[0]].Point(),
                                              data.Mesh.Nodes()[tri[1]].Point()),
                            m_Math.Difference(data.Mesh.Nodes()[tri[0]].Point(),
                                              data.Mesh.Nodes()[tri[2]].Point()));
                        const BpxVector3d local =
                            m_Math.NormalizedOrZero(face.Normal(mu, mv));

                        if (m_Math.Dot(geometric, local) < 0.0)
                            facets.push_back({tri[0], tri[2], tri[1]});
                        else
                            facets.push_back(tri);
                    }

                    ++rewritten;
                }
            }

            if (rewritten > 0)
            {
                std::vector<std::array<std::uint32_t, 3>> kept;
                kept.reserve(facets.size());

                for (std::size_t t = 0; t < facets.size(); ++t)
                {
                    if (t < drop.size() && drop[t] != 0)
                        continue;

                    kept.push_back(facets[t]);
                }

                facets.swap(kept);
            }

            if (std::getenv("BPX_MESH_TRACE") != nullptr)
                std::fprintf(stderr, "[refiner] structured cells=%zu facets=%zu\n",
                             rewritten, facets.size());
        }
    }

    // 7. 拉普拉斯平滑：只动内部点
    //
    // 边界点由"是否有只挂一个三角形的边"判定，而不是靠环节点标记——共形
    // 过程中插在裁剪边上的中点也在边界上，按标记判会把它们挪下曲线、撕开边界。
    {
        const std::size_t total = data.Mesh.Nodes().size();

        std::vector<std::vector<std::uint32_t>> neighbours(total);
        std::vector<std::vector<std::uint32_t>> incident(total);
        std::unordered_map<std::uint64_t, int> edgeUse;

        for (std::size_t t = 0; t < facets.size(); ++t)
        {
            for (int k = 0; k < 3; ++k)
            {
                const std::uint32_t a = facets[t][k];
                const std::uint32_t b = facets[t][(k + 1) % 3];

                neighbours[a].push_back(b);
                neighbours[b].push_back(a);
                incident[a].push_back(static_cast<std::uint32_t>(t));
                incident[b].push_back(static_cast<std::uint32_t>(t));

                edgeUse[m_Keys.UndirectedEdge(a, b)] += 1;
            }
        }

        std::vector<char> onBoundary(total, 0);

        // 格点（结构化格网的角）不参与平滑：它们必须留在原位，否则整片
        // "正交格网 + 单斜线"会被拉成参差的斜四边，规整观感就没了。
        std::vector<char> fixed(total, 0);

        for (const std::uint32_t node : lattice)
        {
            if (node < fixed.size())
                fixed[node] = 1;
        }

        for (const auto& entry : edgeUse)
        {
            if (entry.second != 1)
                continue;

            const std::uint32_t a = static_cast<std::uint32_t>(entry.first >> 32);
            const std::uint32_t b = static_cast<std::uint32_t>(entry.first & 0xFFFFFFFFu);

            onBoundary[a] = 1;
            onBoundary[b] = 1;
        }

        for (int round = 0; round < 3; ++round)
        {
            std::vector<Point2d> candidate = native;

            for (std::uint32_t v = 0; v < total; ++v)
            {
                if (v < onBoundary.size() && onBoundary[v] != 0)
                    continue;

                if (v < fixed.size() && fixed[v] != 0)
                    continue;

                if (neighbours[v].empty())
                    continue;

                double mu = 0.0;
                double mv = 0.0;

                for (std::uint32_t n : neighbours[v])
                {
                    mu += native[n].x;
                    mv += native[n].y;
                }

                const double count = static_cast<double>(neighbours[v].size());
                mu /= count;
                mv /= count;

                candidate[v].x = 0.5 * (candidate[v].x + mu);
                candidate[v].y = 0.5 * (candidate[v].y + mv);
            }

            for (std::uint32_t v = 0; v < total; ++v)
            {
                if (v < onBoundary.size() && onBoundary[v] != 0)
                    continue;

                if (v < fixed.size() && fixed[v] != 0)
                    continue;

                if (candidate[v].x == native[v].x && candidate[v].y == native[v].y)
                    continue;

                const BpxPoint3d position =
                    surface.Value(candidate[v].x, candidate[v].y);

                if (!m_Math.IsFinite(position))
                    continue;

                native[v] = candidate[v];
                data.Mesh.Nodes()[v] = BpxMeshNode(position);

                if (v < data.NodeUV.size())
                {
                    data.NodeUV[v].x = candidate[v].x;
                    data.NodeUV[v].y = candidate[v].y;
                }
            }
        }
    }

    // 8. 写回三角形：绕序已统一，这里原样写回，只丢退化三角形
    data.Mesh.Triangles().resize(
        std::min(triangleBegin, data.Mesh.Triangles().size()));

    const BpxVector3d zeroNormal;

    for (const auto& facet : facets)
        m_TopologyOps.AppendTriangle(data.Mesh, facet[0], facet[1], facet[2], zeroNormal);

    status = BpxMeshStatus::Ok;
    Trace("ok");
    return true;
}
}  // namespace BpxNsMesh

