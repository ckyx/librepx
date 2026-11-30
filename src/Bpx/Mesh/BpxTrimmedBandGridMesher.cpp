#include "BpxTrimmedBandGridMesher.h"

#include "BpxHoleCollarStitcher.h"
#include "BpxMeshDomain.h"
#include "BpxMeshPredicates.h"
#include "BpxMeshRobust.h"
#include "BpxMeshTriangulate.h"
#include "BpxSurface3d.h"
#include "BpxTpFace.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <unordered_map>
#include <utility>
#include <vector>

namespace bpx::mesh
{
using detail::FaceData;
using detail::Point2d;
using detail::RingData;

bool BpxTrimmedBandGridMesher::BuildTrimmedBandGrid(
    const BpxTpFace& face,
    const BpxSurface3d& surface,
    const RingData& outer,
    const std::vector<RingData>& holes,
    FaceData& data,
    const BpxFaceMeshOptions& options,
    BpxMeshStatus& status) const
{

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
    };

    // ---- 环参数包围盒 ----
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

    // 参数空间两个方向的量纲可能完全不同（圆柱 u 是弧度、v 是轴向毫米），
    // 容差必须按各自宽度取；用 1e-3*max(uWidth,vWidth) 会把 u 方向的全部
    // 采样并成一个参数（205mm 的面上 0.2 弧度 ≈ 整个 u 窗口）。
    const double tolU = 1e-3 * uWidth;
    const double tolV = 1e-3 * vWidth;

    // ---- 找四个角点并切链 ----
    std::array<std::size_t, 4> corners{0, 0, 0, 0};

    if (!m_UvGeometry.TrimmedBandCorners(uv, uWidth, vWidth, corners))
    {

        return false;
    }

    std::array<std::vector<Point2d>, 4> chains;
    m_UvGeometry.SliceRing(uv, corners, chains);

    // ---- 四条链分类：2 条 iso-u（rail）+ 2 条 iso-v（arc）----
    //
    // 判定用中位数 + 允许少量野值：环节点的原生参数是 `surface.Project` 反算的，
    // 个别 B 样条反算会落到相邻的局部极小（参数上偏 1e-2 量级），用 min/max
    // 跨度的硬阈值会把整条链判死。这里先数"偏离中位数超过容差的节点比例"，
    // 少数野值直接吸附到中位数（只改参数，不改节点 id 与几何）。
    std::size_t railChain[2] = {0, 0};
    std::size_t arcChain[2] = {0, 0};
    std::size_t railCount = 0;
    std::size_t arcCount = 0;
    double railParam[2] = {0.0, 0.0};
    double arcParam[2] = {0.0, 0.0};

    const auto Median = [](std::vector<double>& values) -> double
    {
        if (values.empty())
            return 0.0;

        const std::size_t mid = values.size() / 2;
        std::nth_element(values.begin(), values.begin() + mid, values.end());

        return values[mid];
    };

    for (std::size_t c = 0; c < 4; ++c)
    {
        std::vector<Point2d>& chain = chains[c];

        if (chain.size() < 2)
            return false;

        std::vector<double> uValues;
        std::vector<double> vValues;
        uValues.reserve(chain.size());
        vValues.reserve(chain.size());

        for (const Point2d& point : chain)
        {
            uValues.push_back(point.x);
            vValues.push_back(point.y);
        }

        const double uMedian = Median(uValues);
        const double vMedian = Median(vValues);

        std::size_t uOutliers = 0;
        std::size_t vOutliers = 0;

        for (const Point2d& point : chain)
        {
            if (std::abs(point.x - uMedian) > tolU)
                ++uOutliers;

            if (std::abs(point.y - vMedian) > tolV)
                ++vOutliers;
        }

        const double outlierLimit = 0.12 * static_cast<double>(chain.size());

        const bool isoU = static_cast<double>(uOutliers) <= outlierLimit &&
                          static_cast<double>(vOutliers) > outlierLimit;
        const bool isoV = static_cast<double>(vOutliers) <= outlierLimit &&
                          static_cast<double>(uOutliers) > outlierLimit;

        if (isoU)
        {
            if (railCount >= 2)
                return false;

            for (Point2d& point : chain)
                point.x = uMedian;

            railParam[railCount] = uMedian;
            railChain[railCount] = c;
            ++railCount;
        }
        else if (isoV)
        {
            if (arcCount >= 2)
                return false;

            for (Point2d& point : chain)
                point.y = vMedian;

            arcParam[arcCount] = vMedian;
            arcChain[arcCount] = c;
            ++arcCount;
        }
        else
        {

            return false;
        }
    }

    if (railCount != 2 || arcCount != 2)
    {

        return false;
    }

    // 把吸附后的常参数写回环节点表：后续按 (u,v) 反查共享节点必须与
    // 网格参数一致，否则会在共享边上重建节点（接缝撕开）。
    for (std::size_t r = 0; r < 2; ++r)
    {
        for (const Point2d& point : chains[railChain[r]])
        {
            for (Point2d& ringPoint : uv)
            {
                if (ringPoint.source == point.source)
                {
                    ringPoint.x = railParam[r];
                    break;
                }
            }
        }
    }

    for (std::size_t a = 0; a < 2; ++a)
    {
        for (const Point2d& point : chains[arcChain[a]])
        {
            for (Point2d& ringPoint : uv)
            {
                if (ringPoint.source == point.source)
                {
                    ringPoint.y = arcParam[a];
                    break;
                }
            }
        }
    }

    // ---- u 周期接缝解卷 ----
    double domainU0 = 0.0;
    double domainU1 = 1.0;
    double domainV0 = 0.0;
    double domainV1 = 1.0;
    surface.ParameterDomain(domainU0, domainU1, domainV0, domainV1);

    if (!std::isfinite(domainU0) || !std::isfinite(domainU1) ||
        !(domainU1 > domainU0))
        return false;

    const double period = domainU1 - domainU0;

    // 模型尺度（闭合判定容差）
    double modelScale = 0.0;
    {
        BpxPoint3d lo = outer.Positions.front();
        BpxPoint3d hi = lo;

        for (const BpxPoint3d& point : outer.Positions)
        {
            lo = BpxPoint3d(std::min(lo.X(), point.X()),
                            std::min(lo.Y(), point.Y()),
                            std::min(lo.Z(), point.Z()));
            hi = BpxPoint3d(std::max(hi.X(), point.X()),
                            std::max(hi.Y(), point.Y()),
                            std::max(hi.Z(), point.Z()));
        }

        const double dx = hi.X() - lo.X();
        const double dy = hi.Y() - lo.Y();
        const double dz = hi.Z() - lo.Z();

        modelScale = std::sqrt(dx * dx + dy * dy + dz * dz);
    }

    const double closeTol = std::max(1e-9, 1e-6 * modelScale);

    bool closedU = true;

    for (int k = 0; k <= 2 && closedU; ++k)
    {
        const double v = vLo + (vHi - vLo) * (0.5 * static_cast<double>(k));
        const BpxPoint3d a = surface.Value(domainU0, v);
        const BpxPoint3d b = surface.Value(domainU1, v);

        if (!m_Math.IsFinite(a) || !m_Math.IsFinite(b))
            closedU = false;
        else
        {
            const double dx = a.X() - b.X();
            const double dy = a.Y() - b.Y();
            const double dz = a.Z() - b.Z();

            if (std::sqrt(dx * dx + dy * dy + dz * dz) > closeTol)
                closedU = false;
        }
    }

    if (closedU && period > 0.0)
    {
        const double railLoParam = std::min(railParam[0], railParam[1]);
        const double railHiParam = std::max(railParam[0], railParam[1]);

        double arcUMin = chains[arcChain[0]].front().x;
        double arcUMax = arcUMin;

        for (std::size_t a = 0; a < 2; ++a)
        {
            for (const Point2d& point : chains[arcChain[a]])
            {
                arcUMin = std::min(arcUMin, point.x);
                arcUMax = std::max(arcUMax, point.x);
            }
        }

        // 弧超出了两条 rail 的 u 窗口 → 该面跨过 u 周期接缝（回绕）
        if (arcUMax > railHiParam + tolU ||
            arcUMin < railLoParam - tolU)
        {
            const auto Unwrap = [&](std::vector<Point2d>& points)
            {
                for (Point2d& point : points)
                {
                    if (point.x < railLoParam + tolU)
                        point.x += period;
                }
            };

            for (std::size_t c = 0; c < 4; ++c)
                Unwrap(chains[c]);

            Unwrap(uv);

            for (std::size_t r = 0; r < 2; ++r)
            {
                if (railParam[r] < railLoParam + tolU)
                    railParam[r] += period;
            }

        }
    }

    // ---- 排序：rail 按 v、arc 按 u ----
    for (std::size_t r = 0; r < 2; ++r)
    {
        std::sort(chains[railChain[r]].begin(), chains[railChain[r]].end(),
                  [](const Point2d& a, const Point2d& b) { return a.y < b.y; });
    }

    for (std::size_t a = 0; a < 2; ++a)
    {
        std::sort(chains[arcChain[a]].begin(), chains[arcChain[a]].end(),
                  [](const Point2d& a, const Point2d& b) { return a.x < b.x; });
    }

    const std::size_t railLow =
        railParam[0] <= railParam[1] ? 0 : 1;
    const std::size_t railHigh = 1 - railLow;
    const std::size_t arcLow =
        arcParam[0] <= arcParam[1] ? 0 : 1;
    const std::size_t arcHigh = 1 - arcLow;

    std::vector<double> railLowV;
    std::vector<double> railHighV;
    std::vector<double> arcLowU;
    std::vector<double> arcHighU;

    for (const Point2d& point : chains[railChain[railLow]])
        railLowV.push_back(point.y);

    for (const Point2d& point : chains[railChain[railHigh]])
        railHighV.push_back(point.y);

    for (const Point2d& point : chains[arcChain[arcLow]])
        arcLowU.push_back(point.x);

    for (const Point2d& point : chains[arcChain[arcHigh]])
        arcHighU.push_back(point.x);

    // ---- 列参数（u）：两条 arc 的并集；行参数（v）：两条 rail 的并集 ----
    const std::vector<double> arcColumns =
        m_UvGeometry.MergeTrimmedBandParams(arcLowU, arcHighU, tolU);
    std::vector<double> rowParams =
        m_UvGeometry.MergeTrimmedBandParams(railLowV, railHighV, tolV);

    // 列必须落在两条 rail 之间，两端列直接用 rail 自己的 u：弧的采样在
    // 参数域接缝附近不一定正好落在 rail 的 u 上（B 样条 pcurve 被拆成两段
    // 时末端会差一个格），此时两侧残余条带由阶梯三角化收口，既不留缝，
    // 也不往共享边上塞新节点。
    std::vector<double> columnParams;
    columnParams.reserve(arcColumns.size() + 2);
    columnParams.push_back(railParam[railLow]);

    for (double u : arcColumns)
    {
        if (u > railParam[railLow] + tolU &&
            u < railParam[railHigh] - tolU)
            columnParams.push_back(u);
    }

    columnParams.push_back(railParam[railHigh]);

    // 行数只需 ≥ 2：矩形侧边只有两个端点时（直母线）本身就只有一个 v 区间，
    // v 方向的加密由下面的曲率/长宽比细分补足。
    if (columnParams.size() < 3 || rowParams.size() < 2)
    {

        return false;
    }

    // ---- v 方向曲率加密 ----
    std::vector<double> rowGrid;
    rowGrid.reserve(rowParams.size() * 2);

    {
        // 曲率加密受 MaxRefinementLevel 的层级约束；长宽比收敛只是把行距拉到与
        // 列距同量级，可展面的 v 方向没有弦高，只靠曲率永远不会加密，不能被层级顶住。
        // 长宽比的真正兜底是后面的 MaxTriangles 预算。
        const int curveSplits =
            1 << std::max(0, std::min(8, options.MaxRefinementLevel));
        const int aspectSplits = 128;
        const double deflection = options.LinearDeflection;

        // 行方向的目标长宽比（行距 / 列距）；超过就细分。
        //
        // 可展面上"与直纹方向垂直"的那一维是直线，沿它加密一个点也换不来
        // 任何法向变化：行距拉长成 100mm 的长条在渲染上与 4mm 的方格子
        // 完全等价（法向只随另一维变化）。专业网格器（Parasolid 的
        // complex7 标准网格）在圆柱/锥面上正是这么做的——沿母线方向只有
        // 两行，跨母线方向按弦高铺满。所以只在非可展面（球/环/双曲率
        // NURBS）上做长宽比收敛。
        const double aspectTarget =
            m_SurfaceTraits.IsDevelopableSurface(surface, uLo, uHi, vLo, vHi, modelScale)
                ? 0.0 : 1.5;

        std::vector<double> probes;
        const int probeCount = 5;

        for (int k = 0; k < probeCount; ++k)
        {
            const double t =
                static_cast<double>(k) / static_cast<double>(probeCount - 1);

            probes.push_back(columnParams.front() +
                             (columnParams.back() - columnParams.front()) * t);
        }

        auto Evaluate = [&](double u, double v, BpxPoint3d& point) -> bool
        {
            double uEval = u;

            if (closedU && period > 0.0)
            {
                uEval = domainU0 + std::fmod(u - domainU0, period);

                if (uEval < domainU0)
                    uEval += period;
            }

            point = surface.Value(uEval, v);

            return m_Math.IsFinite(point);
        };

        for (std::size_t i = 0; i + 1 < rowParams.size(); ++i)
        {
            const double v0 = rowParams[i];
            const double v1 = rowParams[i + 1];

            int splits = 1;

            if (deflection > 1e-12 && v1 > v0)
            {
                for (double u : probes)
                {
                    BpxPoint3d p0 = outer.Positions.front();
                    BpxPoint3d p1 = p0;
                    BpxPoint3d pm = p0;

                    if (!Evaluate(u, v0, p0) || !Evaluate(u, v1, p1) ||
                        !Evaluate(u, 0.5 * (v0 + v1), pm))
                        continue;

                    const double deviation = m_Geometry.ChordDeviation(p0, p1, pm);

                    if (deviation <= deflection)
                        continue;

                    const int required = static_cast<int>(
                        std::ceil(std::sqrt(deviation / deflection)));

                    splits = std::max(splits, required);
                }
            }

            // 曲率（弦高）驱动的加密到此为止，受层级上限约束
            splits = std::min(splits, curveSplits);
            splits = std::max(splits, 1);

            // 长宽比收敛：只按弦高加密时，直段的行距会被 rail 采样拉长到列距的
            // 数倍（列距约 3mm、行距约 8mm），长条三角形在视觉上仍是粗网格。
            // 基准取相邻列距的**中位数**而不是最小值：转弯内侧的列间距会被压到
            // 一半，用最小值会把整片行距都压到它之下，行距反而细过 rail 采样间距，
            // 阶梯三角化在 rail 上被迫做"一粗对多细"的扇形拼接，出现大量
            // 长宽比 >30 的针状三角形。中位数让行距与 rail 采样量级持平。
            if (aspectTarget > 1e-12 && v1 > v0)
            {
                const double uMid = 0.5 * (columnParams.front() +
                                           columnParams.back());
                const double vMid = 0.5 * (v0 + v1);

                BpxPoint3d a0 = outer.Positions.front();
                BpxPoint3d a1 = a0;

                if (Evaluate(uMid, v0, a0) && Evaluate(uMid, v1, a1))
                {
                    const double dx = a0.X() - a1.X();
                    const double dy = a0.Y() - a1.Y();
                    const double dz = a0.Z() - a1.Z();
                    const double vSpan = std::sqrt(dx * dx + dy * dy + dz * dz);

                    std::vector<double> columnSteps;
                    columnSteps.reserve(columnParams.size());

                    for (std::size_t c = 0; c + 1 < columnParams.size(); ++c)
                    {
                        BpxPoint3d q0 = outer.Positions.front();
                        BpxPoint3d q1 = q0;

                        if (!Evaluate(columnParams[c], vMid, q0) ||
                            !Evaluate(columnParams[c + 1], vMid, q1))
                            continue;

                        const double ex = q0.X() - q1.X();
                        const double ey = q0.Y() - q1.Y();
                        const double ez = q0.Z() - q1.Z();
                        const double length =
                            std::sqrt(ex * ex + ey * ey + ez * ez);

                        if (length > 0.0)
                            columnSteps.push_back(length);
                    }

                    double uStep = 0.0;

                    if (!columnSteps.empty())
                    {
                        const std::size_t middle = columnSteps.size() / 2;

                        std::nth_element(columnSteps.begin(),
                                        columnSteps.begin() + middle,
                                        columnSteps.end());

                        uStep = columnSteps[middle];
                    }

                    if (uStep > 1e-12)
                    {
                        const int required = static_cast<int>(
                            std::ceil(vSpan / (aspectTarget * uStep)));

                        splits = std::max(splits,
                                          std::min(required, aspectSplits));
                    }
                }
            }

            splits = std::min(splits, aspectSplits);
            splits = std::max(splits, 1);

            if (options.MinEdgeLength > 1e-12 && v1 > v0)
            {
                BpxPoint3d p0 = outer.Positions.front();
                BpxPoint3d p1 = p0;

                if (Evaluate(probes.front(), v0, p0) &&
                    Evaluate(probes.front(), v1, p1))
                {
                    const double dx = p0.X() - p1.X();
                    const double dy = p0.Y() - p1.Y();
                    const double dz = p0.Z() - p1.Z();
                    const double length = std::sqrt(dx * dx + dy * dy + dz * dz);

                    const int limit = static_cast<int>(
                        std::floor(length / options.MinEdgeLength));

                    splits = std::min(splits, std::max(1, limit));
                }
            }

            rowGrid.push_back(v0);

            for (int s = 1; s < splits; ++s)
            {
                rowGrid.push_back(
                    v0 + (v1 - v0) * static_cast<double>(s) /
                             static_cast<double>(splits));
            }
        }

        rowGrid.push_back(rowParams.back());

        // 三角形预算：加密后超出就放弃加密（保住拓扑优先）
        if (options.MaxTriangles > 0 &&
            (columnParams.size() - 1) * (rowGrid.size() - 1) * 2 >
                options.MaxTriangles)
        {
            rowGrid = rowParams;
        }
    }

    // 带内孔时，孔必须整个落在网格内部：在孔的 v 上下界各补一条行。否则
    // 孔会顶到 rail 行，"逐格挖孔"就退化成"阶梯环贴着面边界"，直接放弃。
    if (!holes.empty() && rowGrid.size() >= 2)
    {
        const double insertTol = 1e-4 * vWidth;

        for (const RingData& hole : holes)
        {
            const std::vector<Point2d> holeUv = hole.StructureUV();

            if (holeUv.size() < 3)
                continue;

            double hvMin = holeUv.front().y;
            double hvMax = hvMin;

            for (const Point2d& point : holeUv)
            {
                hvMin = std::min(hvMin, point.y);
                hvMax = std::max(hvMax, point.y);
            }

            // 补行要留出一条真正的"环带宽度"：行线贴到孔上会让阶梯环与孔环
            // 重合，环带厚度趋零，收口三角化只能出针状/负面积三角形。
            const double bandHeight =
                vWidth / std::max<std::size_t>(1, rowGrid.size() - 1);
            const double margin =
                std::max(0.02 * vWidth, std::min(0.10 * vWidth, bandHeight));

            hvMin -= margin;
            hvMax += margin;

            for (double r : {hvMin, hvMax})
            {
                if (r <= rowGrid.front() + insertTol || r >= rowGrid.back() - insertTol)
                    continue;

                bool exists = false;

                for (double existing : rowGrid)
                {
                    if (std::abs(existing - r) <= insertTol)
                    {
                        exists = true;
                        break;
                    }
                }

                if (!exists)
                    rowGrid.push_back(r);
            }
        }

        std::sort(rowGrid.begin(), rowGrid.end());

    }

    // ---- 建节点：每列一条按 v 升序的节点链 ----
    const std::uint32_t invalid = std::numeric_limits<std::uint32_t>::max();

    // 环上节点反查的容差：原生参数由 Project 反算，噪声约 1e-7·模型尺度，
    // 换算到参数域约 1e-5；相邻行列间距远大于此，所以 1e-4 既安全又能
    // 把"同一个节点"认出来（否则内部行会在共享边上凭空插点，撕开接缝）。
    const double matchTolU = 1e-4 * uWidth;
    const double matchTolV = 1e-4 * vWidth;

    const auto FindRingNode = [&](double u, double v) -> std::uint32_t
    {
        for (const Point2d& point : uv)
        {
            if (std::abs(point.x - u) <= matchTolU &&
                std::abs(point.y - v) <= matchTolV)
                return point.source;
        }

        return invalid;
    };

    std::vector<std::vector<std::uint32_t>> columns(columnParams.size());
    std::vector<std::vector<double>> columnV(columnParams.size());

    const std::size_t lastColumn = columnParams.size() - 1;

    for (std::size_t c = 0; c < columnParams.size(); ++c)
    {
        const double u = columnParams[c];

        // 端列 = rail 自己的节点（与相邻面完全同点）
        const std::vector<double>* vList = &rowGrid;

        if (c == 0)
            vList = &railLowV;
        else if (c == lastColumn)
            vList = &railHighV;

        columns[c].reserve(vList->size());
        columnV[c].reserve(vList->size());

        for (double v : *vList)
        {
            std::uint32_t id = FindRingNode(u, v);

            if (id == invalid)
            {
                double uEval = u;

                if (closedU && period > 0.0)
                {
                    uEval = domainU0 + std::fmod(u - domainU0, period);

                    if (uEval < domainU0)
                        uEval += period;
                }

                const BpxPoint3d point = surface.Value(uEval, v);

                if (!m_Math.IsFinite(point))
                {
                    Rollback();
                    return false;
                }

                id = static_cast<std::uint32_t>(data.Mesh.Nodes().size());
                data.Mesh.Nodes().push_back(BpxMeshNode(point));
                data.NodeUV.push_back(Point2d{u, v, id});
            }

            columns[c].push_back(id);
            columnV[c].push_back(v);
        }

        if (columns[c].size() < 2)
        {
            Rollback();
            return false;
        }
    }

    // ---- 内孔准备：参数度量 + 孔环的多边形 ----
    // 圆柱/圆锥的 u 是弧度、v 是轴向毫米（`Project` 直接返回轴向坐标），
    // 两个方向差一个半径因子，所以 (u,v) 直接当平面坐标时格子必然被判成细长条。
    // 这里用 |S_u|、|S_v| 把参数换算到近似弧长的二维空间，只用于"格子在不在孔
    // 里"和拉链的质量判断；节点参数、NodeUV 一律仍是原生 (u,v)。
    double metricU = 1.0;
    double metricV = 1.0;

    if (!holes.empty())
    {
        double sumU = 0.0;
        double sumV = 0.0;
        std::size_t samples = 0;

        const double hu = std::max(uWidth * 0.01, 1e-9);
        const double hv = std::max(vWidth * 0.01, 1e-9);

        for (int a = 0; a < 3; ++a)
        {
            for (int b = 0; b < 3; ++b)
            {
                const double u = uLo + uWidth * (0.2 + 0.3 * static_cast<double>(a));
                const double v = vLo + vWidth * (0.2 + 0.3 * static_cast<double>(b));

                const BpxPoint3d p0 = surface.Value(u, v);
                const BpxPoint3d pu = surface.Value(u + hu, v);
                const BpxPoint3d pv = surface.Value(u, v + hv);

                if (!m_Math.IsFinite(p0) || !m_Math.IsFinite(pu) ||
                    !m_Math.IsFinite(pv))
                    continue;

                const double dxu = pu.X() - p0.X();
                const double dyu = pu.Y() - p0.Y();
                const double dzu = pu.Z() - p0.Z();
                const double dxv = pv.X() - p0.X();
                const double dyv = pv.Y() - p0.Y();
                const double dzv = pv.Z() - p0.Z();

                sumU += std::sqrt(dxu * dxu + dyu * dyu + dzu * dzu) / hu;
                sumV += std::sqrt(dxv * dxv + dyv * dyv + dzv * dzv) / hv;
                ++samples;
            }
        }

        if (samples != 0)
        {
            metricU = sumU / static_cast<double>(samples);
            metricV = sumV / static_cast<double>(samples);
        }

        if (!(metricU > 0.0) || !(metricV > 0.0) || !std::isfinite(metricU) ||
            !std::isfinite(metricV))
        {
            metricU = 1.0;
            metricV = 1.0;
        }
    }

    // 孔环在"弧长化"二维空间里的多边形：只用于挖格判定与拉链质量判断
    std::vector<std::vector<Point2d>> holePolys;
    std::vector<std::vector<std::uint32_t>> holeIds;

    if (!holes.empty())
    {
        const double uCentre = 0.5 * (railParam[railLow] + railParam[railHigh]);

        for (const RingData& hole : holes)
        {
            std::vector<Point2d> ringUv = hole.StructureUV();

            if (ringUv.size() < 3 || hole.Positions.size() != ringUv.size())
            {
                Rollback();
                return false;
            }

            std::vector<Point2d> poly;
            std::vector<std::uint32_t> ids;
            poly.reserve(ringUv.size());
            ids.reserve(ringUv.size());

            double uMin = std::numeric_limits<double>::max();
            double uMax = -uMin;

            for (const Point2d& point : ringUv)
            {
                double u = point.x;

                // 孔被投影到周期接缝另一侧时，拉到 band 的 u 窗口这一侧
                if (closedU && period > 0.0)
                    u = uCentre + std::remainder(u - uCentre, period);

                uMin = std::min(uMin, u);
                uMax = std::max(uMax, u);

                poly.push_back(Point2d{(u - uLo) * metricU,
                                       (point.y - vLo) * metricV,
                                       point.source});
                ids.push_back(point.source);
            }

            // 孔必须整个落在内部列之间：否则挖格会吃掉 rail，阶梯环不闭合
            if (!(uMin > columnParams.front()) || !(uMax < columnParams.back()))
            {

                Rollback();
                return false;
            }

            holePolys.push_back(std::move(poly));
            holeIds.push_back(std::move(ids));
        }
    }

    // ---- 三角化 ----
    const auto EmitTriangle = [&](std::uint32_t a, double au, double av,
                                  std::uint32_t b, double bu, double bv,
                                  std::uint32_t c, double cu, double cv)
    {
        // 逐顶点法向求和定朝向：中点 uv 在周期缝上会落到背面，
        // 求出的参考法向与三角几何反向，绕序被纠反后整块在背面剔除下消失。
        BpxVector3d reference(0.0, 0.0, 0.0);

        {
            const std::array<std::array<double, 2>, 3> corners{
                std::array<double, 2>{au, av},
                std::array<double, 2>{bu, bv},
                std::array<double, 2>{cu, cv}};

            for (const std::array<double, 2>& corner : corners)
            {
                const BpxVector3d local = m_Math.NormalizedOrZero(
                    face.Normal(corner[0], corner[1]));

                reference = BpxVector3d(reference.X() + local.X(),
                                        reference.Y() + local.Y(),
                                        reference.Z() + local.Z());
            }

            reference = m_Math.NormalizedOrZero(reference);
        }

        if (m_Math.Dot(reference, reference) <= 0.0)
            return;

        m_TopologyOps.AppendTriangle(data.Mesh, a, b, c, reference);
    };

    const std::size_t columnCount = columnParams.size();

    for (std::size_t c = 0; c + 1 < columnCount; ++c)
    {
        // 有内孔时，内部格带改由"逐格挖孔 + 阶梯拉链"铺，这里只保留两条端列
        if (!holes.empty() && c >= 1 && c + 2 <= columnCount - 1)
            continue;

        const std::vector<std::uint32_t>& left = columns[c];
        const std::vector<double>& leftV = columnV[c];
        const std::vector<std::uint32_t>& right = columns[c + 1];
        const std::vector<double>& rightV = columnV[c + 1];

        const double leftU = columnParams[c];
        const double rightU = columnParams[c + 1];

        std::size_t i = 0;
        std::size_t j = 0;

        while (i + 1 < left.size() || j + 1 < right.size())
        {
            if (i + 1 >= left.size())
            {
                EmitTriangle(left.back(), leftU, leftV.back(),
                             right[j], rightU, rightV[j],
                             right[j + 1], rightU, rightV[j + 1]);
                ++j;
            }
            else if (j + 1 >= right.size())
            {
                EmitTriangle(left.back(), leftU, leftV.back(),
                             right.back(), rightU, rightV.back(),
                             left[i], leftU, leftV[i]);
                ++i;
            }
            else if (leftV[i + 1] <= rightV[j + 1])
            {
                EmitTriangle(left[i], leftU, leftV[i],
                             right[j], rightU, rightV[j],
                             left[i + 1], leftU, leftV[i + 1]);
                ++i;
            }
            else
            {
                EmitTriangle(left[i], leftU, leftV[i],
                             right[j], rightU, rightV[j],
                             right[j + 1], rightU, rightV[j + 1]);
                ++j;
            }
        }
    }

    // ---- 内孔：逐格挖孔 + 阶梯环与孔环之间的拉链三角带 ----
    //
    // 带内孔的可展面没有"两条 rail 全等"可利用，孔是悬在面中间的一块。做法：
    //   1) 与孔相交的整格全部挖掉（挖掉的区域是一块包住孔的矩形拼块）；
    //   2) 挖空拼块的外边界是阶梯折线，孔环是密集折线，两者之间用角度扫掠的
    //      拉链带缝合；孔环节点一个不漏、孔环边上不加点，孔外仍是张量网格。
    if (!holes.empty())
    {
        if (columnCount < 4 || rowGrid.size() < 2)
        {
            Rollback();
            return false;
        }

        const std::size_t colBands = columnCount - 3; // 内部列之间的格带
        const std::size_t rowBands = rowGrid.size() - 1;

        // 格子是否与孔相交：四条边、四个角、格心任一落在孔内/被孔穿过都算相交
        const auto CellHitsPolygon = [](double x0, double y0, double x1,
                                        double y1,
                                        const std::vector<Point2d>& poly) -> bool
        {
            if (detail::PointInRing(poly, 0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.0))
                return true;

            for (const Point2d& point : poly)
            {
                if (point.x >= x0 && point.x <= x1 &&
                    point.y >= y0 && point.y <= y1)
                    return true;
            }

            const std::size_t count = poly.size();
            const Point2d box[4] = {{x0, y0, 0}, {x1, y0, 0}, {x1, y1, 0},
                                    {x0, y1, 0}};

            for (std::size_t i = 0; i < count; ++i)
            {
                const Point2d& a = poly[i];
                const Point2d& b = poly[(i + 1) % count];

                for (std::size_t k = 0; k < 4; ++k)
                {
                    if (detail::SegmentsProperlyCross(a, b, box[k],
                                                      box[(k + 1) % 4]))
                        return true;
                }
            }

            return false;
        };

        std::vector<std::vector<char>> cutMasks(
            holePolys.size(), std::vector<char>(colBands * rowBands, 0));

        for (std::size_t h = 0; h < holePolys.size(); ++h)
        {
            const std::vector<Point2d>& poly = holePolys[h];

            for (std::size_t ci = 0; ci < colBands; ++ci)
            {
                const double x0 = (columnParams[ci + 1] - uLo) * metricU;
                const double x1 = (columnParams[ci + 2] - uLo) * metricU;

                for (std::size_t j = 0; j < rowBands; ++j)
                {
                    const double y0 = (rowGrid[j] - vLo) * metricV;
                    const double y1 = (rowGrid[j + 1] - vLo) * metricV;

                    if (!CellHitsPolygon(x0, y0, x1, y1, poly))
                        continue;

                    // 孔碰到列方向的面边界说明孔没有完全落在内部，挖格会让阶梯
                    // 环与面边界重合，直接放弃交给别的路径。行方向允许接触：
                    // 可展带面常常只有两行，孔必然顶在行边界上，阶梯环落在 rail
                    // 节点上接缝仍然连续。
                    if (ci == 0 || ci + 1 == colBands)
                    {

                        Rollback();
                        return false;
                    }

                    cutMasks[h][j * colBands + ci] = 1;
                }
            }
        }

        // 未被挖掉的格子逐个铺两个三角形（孔外区域保持张量网格的规整性）
        for (std::size_t ci = 0; ci < colBands; ++ci)
        {
            const double u0 = columnParams[ci + 1];
            const double u1 = columnParams[ci + 2];

            for (std::size_t j = 0; j < rowBands; ++j)
            {
                bool cut = false;

                for (std::size_t h = 0; h < cutMasks.size(); ++h)
                {
                    if (cutMasks[h][j * colBands + ci] != 0)
                    {
                        cut = true;
                        break;
                    }
                }

                if (cut)
                    continue;

                const double v0 = rowGrid[j];
                const double v1 = rowGrid[j + 1];

                const std::uint32_t a = columns[ci + 1][j];
                const std::uint32_t b = columns[ci + 2][j];
                const std::uint32_t c = columns[ci + 2][j + 1];
                const std::uint32_t d = columns[ci + 1][j + 1];

                EmitTriangle(a, u0, v0, b, u1, v0, c, u1, v1);
                EmitTriangle(a, u0, v0, c, u1, v1, d, u0, v1);
            }
        }

        struct BandLoopVertex
        {
            std::uint32_t Id = 0;
            double U = 0.0;
            double V = 0.0;
            double X = 0.0;
            double Y = 0.0;
        };

        for (std::size_t h = 0; h < holePolys.size() && h < holeIds.size(); ++h)
        {
            const std::vector<char>& mask = cutMasks[h];

            const auto Removed = [&](std::size_t ci, std::size_t j) -> bool
            {
                if (ci >= colBands || j >= rowBands)
                    return false;

                return mask[j * colBands + ci] != 0;
            };

            // 挖空拼块的有向边界：格内按 CCW 走，邻格也被挖掉的那条边不算边界
            std::unordered_map<std::uint64_t, std::uint64_t> nextCorner;
            bool broken = false;

            const auto CornerKey = [](std::size_t c, std::size_t j) -> std::uint64_t
            {
                return (static_cast<std::uint64_t>(c) << 32) |
                       static_cast<std::uint64_t>(j);
            };

            const auto Link = [&](std::uint64_t from, std::uint64_t to)
            {
                if (!nextCorner.emplace(from, to).second)
                    broken = true; // 该顶点出现两条出边：拼块不简单连通
            };

            for (std::size_t ci = 0; ci < colBands && !broken; ++ci)
            {
                for (std::size_t j = 0; j < rowBands && !broken; ++j)
                {
                    if (!Removed(ci, j))
                        continue;

                    const std::size_t c0 = ci + 1; // 网格列号
                    const std::size_t c1 = ci + 2;

                    if (!Removed(ci, j - 1))
                        Link(CornerKey(c0, j), CornerKey(c1, j));

                    if (!Removed(ci + 1, j))
                        Link(CornerKey(c1, j), CornerKey(c1, j + 1));

                    if (!Removed(ci, j + 1))
                        Link(CornerKey(c1, j + 1), CornerKey(c0, j + 1));

                    if (!Removed(ci - 1, j))
                        Link(CornerKey(c0, j + 1), CornerKey(c0, j));
                }
            }

            if (broken || nextCorner.empty())
            {

                Rollback();
                return false;
            }

            std::vector<BandLoopVertex> outerLoop;
            const std::uint64_t start = nextCorner.begin()->first;
            std::uint64_t cursor = start;

            do
            {
                const auto it = nextCorner.find(cursor);

                if (it == nextCorner.end())
                {
                    Rollback();
                    return false;
                }

                const std::size_t c = static_cast<std::size_t>(cursor >> 32);
                const std::size_t j =
                    static_cast<std::size_t>(cursor & 0xFFFFFFFFu);

                if (c >= columns.size() || j >= columns[c].size())
                {
                    Rollback();
                    return false;
                }

                BandLoopVertex vertex;
                vertex.Id = columns[c][j];
                vertex.U = columnParams[c];
                vertex.V = rowGrid[j];
                vertex.X = (vertex.U - uLo) * metricU;
                vertex.Y = (vertex.V - vLo) * metricV;
                outerLoop.push_back(vertex);

                cursor = it->second;

                if (outerLoop.size() > nextCorner.size())
                {
                    Rollback();
                    return false;
                }
            } while (cursor != start);

            if (outerLoop.size() != nextCorner.size())
            {
                Rollback();
                return false;
            }

            std::vector<BandLoopVertex> innerLoop;
            innerLoop.reserve(holeIds[h].size());

            for (std::size_t i = 0; i < holeIds[h].size(); ++i)
            {
                const Point2d& point = holePolys[h][i];

                BandLoopVertex vertex;
                vertex.Id = holeIds[h][i];
                vertex.U = point.x / metricU + uLo;
                vertex.V = point.y / metricV + vLo;
                vertex.X = point.x;
                vertex.Y = point.y;
                innerLoop.push_back(vertex);
            }

            // 阶梯环与孔环之间就是一块"带内孔的窄环带"，直接交给 2D 区域三角化
            // （环-孔桥接 + 耳切）：区域本身等于环带，三角形不可能落到孔里，
            // 而且只用两条环上已有的节点，不往共享边上加新节点。
            std::vector<Point2d> stairPoints;
            stairPoints.reserve(outerLoop.size());

            for (const BandLoopVertex& vertex : outerLoop)
                stairPoints.push_back(Point2d{vertex.X, vertex.Y, vertex.Id});

            std::vector<Point2d> holeRingPoints;
            holeRingPoints.reserve(innerLoop.size());

            for (const BandLoopVertex& vertex : innerLoop)
                holeRingPoints.push_back(Point2d{vertex.X, vertex.Y, vertex.Id});

            // 孔周收口先试"两条闭环缝合"：外环（阶梯环）与内环（孔环）按周长
            // 同步推进，发一圈宽度均匀的放射状三角形；校验不过再用整块耳切兜底。
            bool collarStitched = false;

            {
                BpxHoleCollarStitcher stitcher;
                BpxHoleCollarStitcher::Loop stitchOuter;
                BpxHoleCollarStitcher::Loop stitchInner;

                stitchOuter.Positions.reserve(outerLoop.size());
                stitchOuter.NodeIds.reserve(outerLoop.size());
                stitchInner.Positions.reserve(innerLoop.size());
                stitchInner.NodeIds.reserve(innerLoop.size());

                std::unordered_map<std::uint32_t, std::pair<double, double>> metricById;

                for (const BandLoopVertex& vertex : outerLoop)
                {
                    stitchOuter.Positions.emplace_back(vertex.X, vertex.Y);
                    stitchOuter.NodeIds.push_back(vertex.Id);
                    metricById.emplace(vertex.Id, std::make_pair(vertex.X, vertex.Y));
                }

                for (const BandLoopVertex& vertex : innerLoop)
                {
                    stitchInner.Positions.emplace_back(vertex.X, vertex.Y);
                    stitchInner.NodeIds.push_back(vertex.Id);
                    metricById.emplace(vertex.Id, std::make_pair(vertex.X, vertex.Y));
                }

                std::vector<std::array<std::uint32_t, 3>> stitched;

                if (stitcher.Stitch(stitchOuter, stitchInner, stitched))
                {
                    collarStitched = true;

                    for (const std::array<std::uint32_t, 3>& triangle : stitched)
                    {
                        const auto it0 = metricById.find(triangle[0]);
                        const auto it1 = metricById.find(triangle[1]);
                        const auto it2 = metricById.find(triangle[2]);

                        if (it0 == metricById.end() || it1 == metricById.end() ||
                            it2 == metricById.end())
                        {
                            collarStitched = false;
                            break;
                        }

                        EmitTriangle(
                            triangle[0], it0->second.first / metricU + uLo,
                            it0->second.second / metricV + vLo,
                            triangle[1], it1->second.first / metricU + uLo,
                            it1->second.second / metricV + vLo,
                            triangle[2], it2->second.first / metricU + uLo,
                            it2->second.second / metricV + vLo);
                    }

                    if (!collarStitched)
                    {
                        Rollback();
                        return false;
                    }

                }
            }

            if (!collarStitched)
            {
            const double patchScale = std::max(uWidth * metricU, vWidth * metricV);
            const double ringLengthEps = detail::LengthEpsilon(patchScale);
            const double ringAreaEps = detail::AreaEpsilon(patchScale);

            std::vector<std::uint32_t> ringIndices;
            std::vector<Point2d> ringMerged;

            if (detail::TriangulateRegion2d(stairPoints, {holeRingPoints},
                                            ringLengthEps, ringAreaEps,
                                            ringIndices,
                                            &ringMerged) != BpxMeshStatus::Ok)
            {

                Rollback();
                return false;
            }

            for (std::size_t k = 0; k + 2 < ringIndices.size(); k += 3)
            {
                const Point2d& p0 = ringMerged[ringIndices[k]];
                const Point2d& p1 = ringMerged[ringIndices[k + 1]];
                const Point2d& p2 = ringMerged[ringIndices[k + 2]];

                if (p0.source >= data.Mesh.Nodes().size() ||
                    p1.source >= data.Mesh.Nodes().size() ||
                    p2.source >= data.Mesh.Nodes().size())
                {
                    Rollback();
                    return false;
                }

                EmitTriangle(p0.source, p0.x / metricU + uLo,
                             p0.y / metricV + vLo,
                             p1.source, p1.x / metricU + uLo,
                             p1.y / metricV + vLo,
                             p2.source, p2.x / metricU + uLo,
                             p2.y / metricV + vLo);
            }
            }
        }

        // ---- 覆盖兜底：孔外没被任何三角盖住的格子直接补上 ----
        // 孔周收口走闭环缝合/按行裁孔时，孔的上方（或一侧）偶尔会留下整列没铺
        // 的格子：格子本身不与孔相交、却没被任何三角形引用，显示时就是一条空条。
        // 这里按格心做一次覆盖查询，孔外未覆盖的格子用它的四个角点补两个三角。
        {
            const auto InsideMetricTriangle = [](double px, double py,
                                                 double ax, double ay,
                                                 double bx, double by,
                                                 double cx, double cy) -> bool
            {
                const double d = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);

                if (std::abs(d) < 1e-16)
                    return false;

                const double w0 = ((bx - px) * (cy - py) - (by - py) * (cx - px)) / d;
                const double w1 = ((cx - px) * (ay - py) - (cy - py) * (ax - px)) / d;
                const double w2 = 1.0 - w0 - w1;

                return w0 > 1e-8 && w1 > 1e-8 && w2 > 1e-8;
            };

            std::vector<std::pair<double, double>> triMetric;
            std::vector<std::array<std::uint32_t, 3>> triIds;

            triMetric.reserve(data.Mesh.Triangles().size());
            triIds.reserve(data.Mesh.Triangles().size());

            for (const BpxMeshTriangle& tri : data.Mesh.Triangles())
            {
                if (tri.A >= data.NodeUV.size() || tri.B >= data.NodeUV.size() ||
                    tri.C >= data.NodeUV.size())
                    continue;

                triMetric.emplace_back(
                    std::make_pair((data.NodeUV[tri.A].x - uLo) * metricU,
                                   (data.NodeUV[tri.A].y - vLo) * metricV));
                triMetric.emplace_back(
                    std::make_pair((data.NodeUV[tri.B].x - uLo) * metricU,
                                   (data.NodeUV[tri.B].y - vLo) * metricV));
                triMetric.emplace_back(
                    std::make_pair((data.NodeUV[tri.C].x - uLo) * metricU,
                                   (data.NodeUV[tri.C].y - vLo) * metricV));
                triIds.push_back({tri.A, tri.B, tri.C});
            }

            const std::size_t triTotal = triIds.size();
            std::size_t patchCount = 0;

            for (std::size_t ci = 0; ci < colBands; ++ci)
            {
                const double u0 = columnParams[ci + 1];
                const double u1 = columnParams[ci + 2];

                for (std::size_t j = 0; j < rowBands; ++j)
                {
                    bool cut = false;

                    for (std::size_t h = 0; h < cutMasks.size(); ++h)
                    {
                        if (cutMasks[h][j * colBands + ci] != 0)
                        {
                            cut = true;
                            break;
                        }
                    }

                    if (cut)
                        continue;

                    if (columns[ci + 1].size() <= j + 1 ||
                        columns[ci + 2].size() <= j + 1)
                        continue;

                    const double v0 = rowGrid[j];
                    const double v1 = rowGrid[j + 1];
                    const double px = (0.5 * (u0 + u1) - uLo) * metricU;
                    const double py = (0.5 * (v0 + v1) - vLo) * metricV;

                    bool covered = false;

                    for (std::size_t t = 0; t < triTotal && !covered; ++t)
                    {
                        const std::array<std::uint32_t, 3>& ids = triIds[t];
                        const std::pair<double, double>& a = triMetric[3 * t];
                        const std::pair<double, double>& b = triMetric[3 * t + 1];
                        const std::pair<double, double>& c = triMetric[3 * t + 2];

                        covered = InsideMetricTriangle(px, py, a.first, a.second,
                                                       b.first, b.second,
                                                       c.first, c.second);

                        (void)ids;
                    }

                    if (covered)
                        continue;

                    const std::uint32_t a = columns[ci + 1][j];
                    const std::uint32_t b = columns[ci + 2][j];
                    const std::uint32_t c = columns[ci + 2][j + 1];
                    const std::uint32_t d = columns[ci + 1][j + 1];

                    EmitTriangle(a, u0, v0, b, u1, v0, c, u1, v1);
                    EmitTriangle(a, u0, v0, c, u1, v1, d, u0, v1);

                    ++patchCount;
                }
            }

        }

        // 挖掉的格会留下没人引用的格点：按 id 压缩，避免面里挂一堆孤立点
        std::vector<char> used(data.Mesh.Nodes().size(), 0);

        for (const BpxMeshTriangle& triangle : data.Mesh.Triangles())
        {
            used[triangle.A] = 1;
            used[triangle.B] = 1;
            used[triangle.C] = 1;
        }

        bool strayNode = false;

        for (std::size_t id = nodeMark; id < used.size(); ++id)
        {
            if (used[id] == 0)
            {
                strayNode = true;
                break;
            }
        }

        if (strayNode && data.NodeUV.size() == data.Mesh.Nodes().size())
        {
            std::vector<BpxMeshNode> nodes;
            std::vector<Point2d> nodeUvs;
            std::vector<std::uint32_t> remap(used.size(), 0);

            nodes.reserve(data.Mesh.Nodes().size());
            nodeUvs.reserve(data.NodeUV.size());

            for (std::size_t id = 0; id < used.size(); ++id)
            {
                if (id >= nodeMark && used[id] == 0)
                {
                    remap[id] = 0xFFFFFFFFu;
                    continue;
                }

                remap[id] = static_cast<std::uint32_t>(nodes.size());
                nodes.push_back(data.Mesh.Nodes()[id]);
                nodeUvs.push_back(data.NodeUV[id]);
            }

            data.Mesh.Nodes().swap(nodes);
            data.NodeUV.swap(nodeUvs);

            for (std::size_t t = 0; t < data.Mesh.Triangles().size(); ++t)
            {
                BpxMeshTriangle& triangle = data.Mesh.Triangles()[t];
                triangle.A = remap[triangle.A];
                triangle.B = remap[triangle.B];
                triangle.C = remap[triangle.C];
            }
        }
    }

    if (data.Mesh.Triangles().size() == triangleMark)
    {

        Rollback();
        return false;
    }

    std::vector<const RingData*> allRings{&outer};

    for (const RingData& hole : holes)
        allRings.push_back(&hole);

    if (!m_TriangulationOps.CoversRingNodes(allRings, data.Mesh, triangleMark))
    {

        Rollback();
        return false;
    }

    if (!m_TriangulationOps.BandTopologyClean(data.Mesh, 0))
    {

        Rollback();
        return false;
    }

    m_TopologyOps.FillAnalyticNormals(surface, data.NodeUV, data.Mesh);
    status = BpxMeshStatus::Ok;

    return true;
}  // BuildTrimmedBandGrid
}  // namespace bpx::mesh
