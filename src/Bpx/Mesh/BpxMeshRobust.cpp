#include "BpxMeshRobust.h"

#include "BpxMeshDomain.h"
#include "BpxSurface3d.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include "BpxNs.h"

namespace BpxNsMesh
{

namespace
{
bool AccumulateCurvature(const BpxSurface3d& surface,
                         bool alongU,
                         double uMin, double uMax,
                         double vMin, double vMax,
                         double& arc, double& turn)
{
    const BpxMeshMath math;
    constexpr int kLines = 3;
    constexpr int kStations = 9;

    arc = 0.0;
    turn = 0.0;

    for (int line = 0; line < kLines; ++line)
    {
        const double fixed = 0.25 + 0.25 * static_cast<double>(line);
        bool hasPrevious = false;
        BpxPoint3d previousPoint(0.0, 0.0, 0.0);
        BpxVector3d previousNormal;

        for (int k = 0; k < kStations; ++k)
        {
            const double t = static_cast<double>(k) /
                             static_cast<double>(kStations - 1);
            const double u = alongU ? uMin + (uMax - uMin) * t
                                    : uMin + (uMax - uMin) * fixed;
            const double v = alongU ? vMin + (vMax - vMin) * fixed
                                    : vMin + (vMax - vMin) * t;

            const BpxPoint3d point = surface.Value(u, v);
            BpxVector3d normal = surface.Normal(u, v);

            if (!math.IsFinite(point) || !std::isfinite(normal.X()) ||
                !std::isfinite(normal.Y()) || !std::isfinite(normal.Z()))
            {
                return false;
            }

            const double length = normal.Length();
            if (!(length > 1e-12))
                return false;
            normal = normal * (1.0 / length);

            if (hasPrevious)
            {
                const double step = BpxNsMeshDetail::PointDistance(previousPoint, point);
                if (!std::isfinite(step))
                    return false;
                arc += step;

                const double cosine = std::max(
                    -1.0, std::min(1.0, BpxNsMeshDetail::Dot(previousNormal, normal) /
                                            (previousNormal.Length() *
                                             normal.Length())));
                const double angle = std::acos(cosine);
                if (std::isfinite(angle))
                    turn += angle;
            }

            previousPoint = point;
            previousNormal = normal;
            hasPrevious = true;
        }
    }

    return std::isfinite(arc) && std::isfinite(turn);
}
}  // namespace

bool MeasureAxisCurvature(const BpxSurface3d& surface,
                          bool alongU,
                          double uMin, double uMax,
                          double vMin, double vMax,
                          double& arc, double& turn)
{
    if (!AccumulateCurvature(surface, alongU, uMin, uMax, vMin, vMax, arc, turn))
        return false;

    // 截线是三条，累加值要摊回单条，格数才是沿该方向的实际格数
    constexpr double kLines = 3.0;
    arc /= kLines;
    turn /= kLines;

    return true;
}

int CellsForAxisCurvature(double arc,
                          double turn,
                          double linearDeflection,
                          double angularDeflection,
                          int minCells,
                          int maxCells,
                          double targetEdge)
{
    minCells = std::max(1, minCells);
    maxCells = std::max(minCells, maxCells);

    if (!(arc > 0.0) || !std::isfinite(arc))
        return minCells;

    constexpr double kPi = 3.141592653589793238462643383279502884;
    const double deflection = std::max(linearDeflection, 1e-12);
    const double theta = std::max(std::min(angularDeflection, kPi), 1e-3);

    // 平面（turn≈0）用最小转角下限避免 R→∞；此时弦高约束自然给出最少格数。
    const double radius = arc / std::max(turn, theta * 0.25);
    const double byChord = std::sqrt(8.0 * radius * deflection);
    const double byTurn = radius * theta;
    const double step = std::min(byChord, byTurn);

    if (!(step > 0.0) || !std::isfinite(step))
        return minCells;

    const double cells = std::ceil(arc / step);

    if (!std::isfinite(cells) || cells <= 0.0)
        return minCells;

    // 整件元件尺寸：曲率只决定"至少要切几格"，元件尺寸决定"最多能跨多大"。
    // 直母线方向的曲率是 0，光靠弦高会退化成一两个大格，跨面密度就对不上。
    double sized = cells;

    if (targetEdge > 0.0 && std::isfinite(targetEdge) && arc > 0.0)
        sized = std::max(sized, std::ceil(arc / targetEdge));

    // 平面（turn≈0）的弦高约束会退化成"一两个大格"，方向密度必须由 minCells 兜底，
    // 否则同一张平面在放大后格数反而变少（弦高随尺度线性放大所致）。
    return static_cast<int>(
        std::max<double>(minCells, std::min<double>(maxCells, sized)));
}

BpxMeshAcceptance EvaluateFaceMeshAcceptance(
    const BpxMesh& mesh,
    const std::vector<BpxNsMeshDetail::Point2d>& nodeUv,
    const BpxSurface3d* surface,
    const std::vector<std::vector<BpxPoint3d>>& ringPoints,
    double linearDeflection,
    bool enforceRingEdges)
{
    const BpxMeshTopoKeys keys;
    const BpxMeshGeometry geometry;
    const BpxMeshMath math;

    BpxMeshAcceptance report;
    report.TriangleCount = mesh.Triangles().size();

    const std::size_t nodeCount = mesh.Nodes().size();
    std::unordered_map<std::uint64_t, int> edgeUse;
    std::unordered_map<std::uint64_t, int> directedUse;
    std::unordered_set<std::uint64_t> triangles;
    std::vector<char> used(nodeCount, 0);

    double minAngle = std::numeric_limits<double>::infinity();
    double maxAspect = 0.0;
    double minEdge = std::numeric_limits<double>::infinity();

    for (const BpxMeshTriangle& tri : mesh.Triangles())
    {
        const std::uint32_t ids[3] = {tri.A, tri.B, tri.C};

        bool invalidIndex = false;
        for (std::uint32_t id : ids)
        {
            if (id >= nodeCount)
                invalidIndex = true;
            else
                used[id] = 1;
        }

        if (invalidIndex)
        {
            ++report.InvalidIndices;
            continue;
        }

        if (!triangles.insert(keys.Triangle(ids[0], ids[1], ids[2])).second)
            ++report.DuplicateTriangles;

        for (int k = 0; k < 3; ++k)
        {
            const std::uint32_t a = ids[k];
            const std::uint32_t b = ids[(k + 1) % 3];
            ++edgeUse[keys.UndirectedEdge(a, b)];
            if (++directedUse[keys.DirectedEdge(a, b)] > 1)
                ++report.DirectedDuplicates;
        }

        const BpxPoint3d& pa = mesh.Nodes()[ids[0]].Point();
        const BpxPoint3d& pb = mesh.Nodes()[ids[1]].Point();
        const BpxPoint3d& pc = mesh.Nodes()[ids[2]].Point();

        if (!math.IsFinite(pa) || !math.IsFinite(pb) || !math.IsFinite(pc))
        {
            ++report.DegenerateTriangles;
            continue;
        }

        const double ab = math.Distance(pa, pb);
        const double bc = math.Distance(pb, pc);
        const double ca = math.Distance(pc, pa);
        const double longest = std::max({ab, bc, ca});
        const double shortest = std::min({ab, bc, ca});

        const BpxVector3d cross = BpxNsMeshDetail::Cross(BpxNsMeshDetail::Difference(pb, pa),
                                                BpxNsMeshDetail::Difference(pc, pa));
        const double area2 = BpxNsMeshDetail::Dot(cross, cross);
        const double relativeArea = longest * longest * 1e-8;

        if (!(longest > 0.0) || !(shortest > 0.0) ||
            !(area2 > relativeArea * relativeArea) || !std::isfinite(area2))
        {
            ++report.DegenerateTriangles;
            continue;
        }

        minAngle = std::min(minAngle,
                            geometry.TriangleMinAngleDegrees(bc, ab, ca));
        minAngle = std::min(minAngle,
                            geometry.TriangleMinAngleDegrees(ca, ab, bc));
        minAngle = std::min(minAngle,
                            geometry.TriangleMinAngleDegrees(ab, bc, ca));
        minEdge = std::min(minEdge, shortest);
        maxAspect = std::max(maxAspect, longest * longest / std::sqrt(area2));
    }

    for (const auto& entry : edgeUse)
    {
        if (entry.second > 2)
            ++report.NonManifoldEdges;
    }

    // 环段覆盖：端点都在网格里还不够，环上相邻两点必须直接构成三角形边。
    // 面内私自补边界点会把原段拆成 a-p、p-b，端点仍被引用，但原段 a-b 消失，
    // 相邻面就看到 T-junction。
    //
    // 判定按几何位置而不是节点编号：不同网格器会重建自己的节点表（条带只保留
    // 角点、结构化网格自己排布行列），环上的 sample 编号与最终节点不再一一对应，
    // 位置才是共享边的事实。
    if (!ringPoints.empty())
    {
        double diagonal = 0.0;
        BpxPoint3d low(0.0, 0.0, 0.0);
        BpxPoint3d high(0.0, 0.0, 0.0);
        bool hasNode = false;

        for (std::uint32_t id = 0; id < nodeCount; ++id)
        {
            if (used[id] == 0)
                continue;

            const BpxPoint3d& point = mesh.Nodes()[id].Point();

            if (!math.IsFinite(point))
                continue;

            if (!hasNode)
            {
                low = point;
                high = point;
                hasNode = true;
                continue;
            }

            low = BpxPoint3d(std::min(low.X(), point.X()),
                             std::min(low.Y(), point.Y()),
                             std::min(low.Z(), point.Z()));
            high = BpxPoint3d(std::max(high.X(), point.X()),
                              std::max(high.Y(), point.Y()),
                              std::max(high.Z(), point.Z()));
        }

        if (hasNode)
            diagonal = BpxNsMeshDetail::PointDistance(low, high);

        const double scale = diagonal > 0.0 ? diagonal : 1.0;
        const double matchTolerance = 1e-9 * scale;
        const double collinearTolerance = 1e-6 * scale;
        const double cellSize = std::max(2.0 * matchTolerance, 1e-12);

        const auto CellHash = [](std::int64_t x, std::int64_t y, std::int64_t z)
        {
            std::uint64_t hash = static_cast<std::uint64_t>(x) * 73856093ull;
            hash ^= static_cast<std::uint64_t>(y) * 19349663ull;
            hash ^= static_cast<std::uint64_t>(z) * 83492791ull;
            return hash;
        };

        std::unordered_map<std::uint64_t, std::vector<std::uint32_t>> cells;

        for (std::uint32_t id = 0; id < nodeCount; ++id)
        {
            if (used[id] == 0)
                continue;

            const BpxPoint3d& point = mesh.Nodes()[id].Point();

            if (!math.IsFinite(point))
                continue;

            const std::int64_t x =
                static_cast<std::int64_t>(std::floor(point.X() / cellSize));
            const std::int64_t y =
                static_cast<std::int64_t>(std::floor(point.Y() / cellSize));
            const std::int64_t z =
                static_cast<std::int64_t>(std::floor(point.Z() / cellSize));

            cells[CellHash(x, y, z)].push_back(id);
        }

        constexpr std::uint32_t kNoNode = 0xFFFFFFFFu;

        // 位置匹配：只在被三角形引用的节点里找，容差内取最近的一颗。
        const auto MatchNode = [&](const BpxPoint3d& point) -> std::uint32_t
        {
            if (!math.IsFinite(point))
                return kNoNode;

            const std::int64_t cx =
                static_cast<std::int64_t>(std::floor(point.X() / cellSize));
            const std::int64_t cy =
                static_cast<std::int64_t>(std::floor(point.Y() / cellSize));
            const std::int64_t cz =
                static_cast<std::int64_t>(std::floor(point.Z() / cellSize));

            std::uint32_t matched = kNoNode;
            double bestDistance = matchTolerance;

            for (std::int64_t dx = -1; dx <= 1; ++dx)
            {
                for (std::int64_t dy = -1; dy <= 1; ++dy)
                {
                    for (std::int64_t dz = -1; dz <= 1; ++dz)
                    {
                        const auto it =
                            cells.find(CellHash(cx + dx, cy + dy, cz + dz));

                        if (it == cells.end())
                            continue;

                        for (std::uint32_t id : it->second)
                        {
                            const double distance = BpxNsMeshDetail::PointDistance(
                                mesh.Nodes()[id].Point(), point);

                            if (distance <= bestDistance)
                            {
                                bestDistance = distance;
                                matched = id;
                            }
                        }
                    }
                }
            }

            return matched;
        };

        for (const auto& ring : ringPoints)
        {
            const std::size_t count = ring.size();

            if (count == 0)
                continue;

            // 逐边等分采样会把一条几何直线拆成很多段：这些中间点在几何上不
            // 构成拼接义务，条带/结构化网格把整段合成一条边是正确的。
            std::vector<char> redundant(count, 0);
            std::size_t keptCount = count;

            if (count >= 3)
            {
                for (std::size_t i = 0; i < count; ++i)
                {
                    const BpxPoint3d& pa = ring[(i + count - 1) % count];
                    const BpxPoint3d& pb = ring[i];
                    const BpxPoint3d& pc = ring[(i + 1) % count];

                    const BpxVector3d span = BpxNsMeshDetail::Difference(pc, pa);
                    const double length2 = BpxNsMeshDetail::Dot(span, span);

                    if (!(length2 > 0.0))
                        continue;

                    const double t = std::max(
                        0.0, std::min(1.0,
                                      BpxNsMeshDetail::Dot(BpxNsMeshDetail::Difference(pb, pa), span) /
                                          length2));
                    const BpxPoint3d closest(pa.X() + span.X() * t,
                                             pa.Y() + span.Y() * t,
                                             pa.Z() + span.Z() * t);

                    if (BpxNsMeshDetail::PointDistance(pb, closest) <= collinearTolerance)
                    {
                        redundant[i] = 1;
                        --keptCount;
                    }
                }
            }

            // 整环落在一条直线上（退化环）时不做简化，按原始点判定。
            if (keptCount == 0)
                std::fill(redundant.begin(), redundant.end(), 0);

            std::size_t previousKept = count;
            std::size_t firstKept = count;
            std::uint32_t previousNode = kNoNode;
            std::uint32_t firstNode = kNoNode;

            for (std::size_t i = 0; i < count; ++i)
            {
                if (redundant[i])
                    continue;

                const std::uint32_t node = MatchNode(ring[i]);

                if (node == kNoNode)
                    ++report.UnreferencedRingNodes;

                if (previousKept == count)
                {
                    firstKept = i;
                    firstNode = node;
                }
                else if (previousNode != kNoNode && node != kNoNode &&
                         previousNode != node &&
                         edgeUse.find(keys.UndirectedEdge(previousNode, node)) ==
                             edgeUse.end())
                {
                    ++report.MissingRingEdges;
                }

                previousNode = node;
                previousKept = i;
            }

            if (firstKept < count && previousKept < count &&
                previousKept != firstKept)
            {
                if (previousNode != kNoNode && firstNode != kNoNode &&
                    previousNode != firstNode &&
                    edgeUse.find(keys.UndirectedEdge(previousNode, firstNode)) ==
                        edgeUse.end())
                {
                    ++report.MissingRingEdges;
                }
            }
        }

        // 网格边界必须落在裁剪环上：边界点若不在任何环采样点上，说明这条
        // 路径另排了一套边界（条带/Coons 会在直边上自造分割点），相邻面
        // 必然出现 T-junction——与几何贴合度无关，是拓扑违约。
        std::unordered_map<std::uint64_t, std::vector<BpxPoint3d>> ringCells;

        for (const auto& ring : ringPoints)
        {
            for (const BpxPoint3d& point : ring)
            {
                if (!math.IsFinite(point))
                    continue;

                const std::int64_t x = static_cast<std::int64_t>(
                    std::floor(point.X() / cellSize));
                const std::int64_t y = static_cast<std::int64_t>(
                    std::floor(point.Y() / cellSize));
                const std::int64_t z = static_cast<std::int64_t>(
                    std::floor(point.Z() / cellSize));

                ringCells[CellHash(x, y, z)].push_back(point);
            }
        }

        const auto OnRing = [&](const BpxPoint3d& point) -> bool
        {
            if (!math.IsFinite(point))
                return false;

            const std::int64_t cx = static_cast<std::int64_t>(
                std::floor(point.X() / cellSize));
            const std::int64_t cy = static_cast<std::int64_t>(
                std::floor(point.Y() / cellSize));
            const std::int64_t cz = static_cast<std::int64_t>(
                std::floor(point.Z() / cellSize));

            for (std::int64_t dx = -1; dx <= 1; ++dx)
            {
                for (std::int64_t dy = -1; dy <= 1; ++dy)
                {
                    for (std::int64_t dz = -1; dz <= 1; ++dz)
                    {
                        const auto it =
                            ringCells.find(CellHash(cx + dx, cy + dy, cz + dz));

                        if (it == ringCells.end())
                            continue;

                        for (const BpxPoint3d& sample : it->second)
                        {
                            if (BpxNsMeshDetail::PointDistance(sample, point) <=
                                matchTolerance)
                            {
                                return true;
                            }
                        }
                    }
                }
            }

            return false;
        };

        for (const auto& entry : edgeUse)
        {
            if (entry.second != 1)
                continue;

            const std::uint32_t a =
                static_cast<std::uint32_t>(entry.first >> 32);
            const std::uint32_t b =
                static_cast<std::uint32_t>(entry.first & 0xffffffffu);

            if (a >= nodeCount || b >= nodeCount)
                continue;

            if (!OnRing(mesh.Nodes()[a].Point()) ||
                !OnRing(mesh.Nodes()[b].Point()))
            {
                ++report.OffRingBoundaryNodes;
            }
        }
    }

    if (std::isfinite(minAngle))
        report.MinAngleDeg = minAngle;
    if (std::isfinite(minEdge))
        report.MinEdge = minEdge;
    report.MaxAspect = maxAspect;

    // 弦高按内部边抽样：边界段的弦高属于共享边采样器的职责，不在这里重复校验。
    // 抽样上限保证大网格的验收仍是 O(1) 次曲面求值，按键排序让结果可复现。
    if (surface != nullptr && nodeUv.size() == nodeCount && linearDeflection > 0.0)
    {
        std::vector<std::uint64_t> interior;
        interior.reserve(edgeUse.size());

        for (const auto& entry : edgeUse)
        {
            if (entry.second == 2)
                interior.push_back(entry.first);
        }

        std::sort(interior.begin(), interior.end());
        constexpr std::size_t kMaxSamples = 2048;
        const std::size_t step = std::max<std::size_t>(
            1, interior.size() / kMaxSamples);

        for (std::size_t i = 0; i < interior.size(); i += step)
        {
            const std::uint32_t a =
                static_cast<std::uint32_t>(interior[i] >> 32);
            const std::uint32_t b =
                static_cast<std::uint32_t>(interior[i] & 0xffffffffu);

            const BpxPoint3d& pa = mesh.Nodes()[a].Point();
            const BpxPoint3d& pb = mesh.Nodes()[b].Point();
            const BpxPoint3d chord(
                0.5 * (pa.X() + pb.X()),
                0.5 * (pa.Y() + pb.Y()),
                0.5 * (pa.Z() + pb.Z()));

            // 弦高按定义量：弦中点到曲面的距离。两种估计取小——参数中点回投
            // 在折叠/接缝 UV 上会飘到对侧（虚高到 1.6），Project 回投在参数化
            // 病态的曲面上带反投影残差（同样虚高），取小才是真实贴合偏差。
            double mu = 0.0;
            double mv = 0.0;

            double deviation = std::numeric_limits<double>::infinity();

            if (a < nodeUv.size() && b < nodeUv.size())
            {
                const BpxNsMeshDetail::Point2d& ua = nodeUv[a];
                const BpxNsMeshDetail::Point2d& ub = nodeUv[b];

                const BpxPoint3d uvMid =
                    surface->Value(0.5 * (ua.x + ub.x), 0.5 * (ua.y + ub.y));

                if (math.IsFinite(uvMid))
                    deviation = BpxNsMeshDetail::PointDistance(uvMid, chord);
            }

            // 反投影是牛顿迭代，比一次 Value 贵一个量级：参数中点已经贴合到
            // 半个容差以内时，取小也只会更小，不可能改变"是否超差"的结论，
            // 这次迭代可以省掉（整件网格化曾因此每张 B 样条面多花 0.2s）。
            const bool needProject =
                !std::isfinite(deviation) || deviation > 0.5 * linearDeflection;

            if (needProject && surface->Project(chord, mu, mv))
            {
                const BpxPoint3d projected = surface->Value(mu, mv);

                if (math.IsFinite(projected))
                {
                    const double projectedDeviation =
                        BpxNsMeshDetail::PointDistance(projected, chord);

                    deviation = std::isfinite(deviation)
                                    ? std::min(deviation, projectedDeviation)
                                    : projectedDeviation;
                }
            }

            if (!std::isfinite(deviation))
                continue;

            report.MaxChordDeviation =
                std::max(report.MaxChordDeviation, deviation);
        }
    }

    report.IsValid = report.InvalidIndices == 0 &&
                     report.DegenerateTriangles == 0 &&
                     report.DuplicateTriangles == 0 &&
                     report.DirectedDuplicates == 0 &&
                     report.NonManifoldEdges == 0 &&
                     report.UnreferencedRingNodes == 0 &&
                     report.OffRingBoundaryNodes == 0 &&
                     (!enforceRingEdges || report.MissingRingEdges == 0);
    return report;
}

int CurvatureGridResolution(const BpxSurface3d& surface,
                            double uMin, double uMax,
                            double vMin, double vMax,
                            double linearDeflection,
                            double angularDeflection,
                            int minCells,
                            int maxCells,
                            std::size_t maxTriangles,
                            double targetEdge)
{
    minCells = std::max(1, minCells);
    maxCells = std::max(minCells, maxCells);

    if (!(linearDeflection > 0.0) || !std::isfinite(linearDeflection) ||
        !(uMax > uMin) || !(vMax > vMin) ||
        !std::isfinite(uMin) || !std::isfinite(uMax) ||
        !std::isfinite(vMin) || !std::isfinite(vMax))
    {
        return minCells;
    }

    double arcU = 0.0;
    double turnU = 0.0;
    double arcV = 0.0;
    double turnV = 0.0;

    if (!AccumulateCurvature(surface, true, uMin, uMax, vMin, vMax,
                             arcU, turnU) ||
        !AccumulateCurvature(surface, false, uMin, uMax, vMin, vMax,
                             arcV, turnV))
    {
        return minCells;
    }

    int resolution = std::max(
        CellsForAxisCurvature(arcU, turnU, linearDeflection,
                              angularDeflection, minCells, maxCells, targetEdge),
        CellsForAxisCurvature(arcV, turnV, linearDeflection,
                              angularDeflection, minCells, maxCells, targetEdge));

    if (maxTriangles > 0)
    {
        const int budgetCells = static_cast<int>(
            std::sqrt(static_cast<double>(maxTriangles) / 2.0));
        resolution = std::max(minCells, std::min(resolution, budgetCells));
    }

    return resolution;
}

double ScoreMeshAcceptance(const BpxMeshAcceptance& acceptance,
                           double linearDeflection)
{
    if (!acceptance.IsValid)
        return -std::numeric_limits<double>::infinity();

    // 三层口径，从强到弱，每层都是量纲有界的：
    //
    //   1. 精度（决定性）：内部边弦高超过线性偏差就是违约，按超出倍数线性罚。
    //      几何精度是契约，不能拿形状分去换。
    //   2. 形状：最小角（45° 封顶，0..1 归一，最大 10 分）；长宽比超出 8 的
    //      部分（92 封顶，最大 3 分）。
    //   3. 规模：三角形数 ×1e-4，只在精度与形状都相同时打破平局。
    //
    // 旧公式以 minAngle 为基数、aspect 线性无上限地扣，结果是几十个三角形的
    // 粗网格（长宽比 40）能把几百个三角形、长宽比 1700 的正常网格压下去。
    double score = 0.0;

    if (linearDeflection > 0.0)
    {
        const double ratio = acceptance.MaxChordDeviation / linearDeflection;

        if (ratio > 1.0)
            score -= 100.0 * (ratio - 1.0);
    }

    score += 10.0 * (std::min(acceptance.MinAngleDeg, 45.0) / 45.0);

    const double aspectExcess =
        std::min(std::max(acceptance.MaxAspect - 8.0, 0.0), 92.0);
    score -= 3.0 * (aspectExcess / 92.0);

    // 短边用的是绝对 mm 量纲，只能作提示：同样的 0.01mm 在 1mm 小面上是病态、
    // 在 1m 大面上完全正常，不能让它主导跨尺度的排序。
    if (acceptance.MinEdge > 0.0 && acceptance.MinEdge < 0.05)
        score -= 5.0;

    score -= 1e-4 * static_cast<double>(acceptance.TriangleCount);
    return score;
}

}  // namespace BpxNsMesh

namespace BpxNsMeshDetail
{
void ValidateDeflection(double value, const char* name)
{
    if (!std::isfinite(value) || value <= 0.0)
    {
        throw std::invalid_argument(
            std::string("BpxIncrementalMesh: ") + name +
            " must be finite and positive");
    }
}
}  // namespace BpxNsMeshDetail

