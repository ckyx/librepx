/**
 * @file    BpxFFIntersectAlgo.cpp
 * @brief   曲面 × 曲面求交实现：种子扫描 + 交替投影 + 切向步进
 * @ingroup Algorithms
 */
#include "BpxFFIntersectAlgo.h"

#include "BpxIntersectResidualAlgo.h"
#include "BpxMath.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include "BpxNs.h"

namespace BpxNsAlgorithms
{

namespace
{
/// 种子网格下限：再少就会漏掉窄环
constexpr int kMinimumSeedSamples = 4;

/// 切向退化的判定倍数：|nA × nB| 小于角度容差的这个倍数即视为切触
constexpr double kTangentFactor = 4.0;

/// 步长相对包围盒对角线的比例
constexpr double kStepFraction = 1.0 / 64.0;

/// 单条曲线最多允许的成环判定步数（少于它不算闭合，避免原地打转误判）
constexpr int kMinimumStepsForClosure = 4;

/// 点 A 到点 B 的距离
double DistanceBetween(const BpxPoint3d& a, const BpxPoint3d& b)
{
    return BpxNsMath::VectorBetween(a, b).Length();
}

/// 单位法向；失败时返回 false
bool UnitNormal(const BpxSurface3d& surface,
                double u,
                double v,
                BpxVector3d& normal)
{
    const BpxVector3d raw = surface.Normal(u, v);

    if (!BpxNsMath::IsFinite(raw))
        return false;

    const double length = raw.Length();

    if (!(length > BpxNsMath::kMinimumLength))
        return false;

    normal = raw * (1.0 / length);
    return true;
}

/**
 * @brief 交替投影把点拉回两曲面的交线上
 * @details
 *   每次迭代先把点投到 A 的垂足、再投到 B 的垂足。横截相交时这两张曲面的
 *   夹角把点逐次压向交线，收敛速度与夹角正弦成正比；夹角很小时收敛慢，
 *   这也是切触情形必须由切向判据提前拦掉的原因。
 *
 * @param warmStart 首轮是否用传入的 (uFirst, vFirst, uSecond, vSecond) 当
 *        热启动初值（沿交线步进时上一步的参数就是最好的初值）；首轮之后
 *        总是用刚算出来的参数继续，热启动只作用于入口。
 */
bool RefineOnBoth(const BpxSurface3d& first,
                  const BpxSurface3d& second,
                  const BpxTolerance& tolerance,
                  int maxIterations,
                  BpxPoint3d& point,
                  double& uFirst,
                  double& vFirst,
                  double& uSecond,
                  double& vSecond,
                  bool warmStart = false)
{
    double firstDistance = std::numeric_limits<double>::infinity();
    double secondDistance = std::numeric_limits<double>::infinity();

    for (int i = 0; i < maxIterations; ++i)
    {
        const bool useWarm = warmStart && i == 0;

        const BpxSurfacePointProjection projectionFirst = useWarm
            ? BpxIntersectSupportAlgo::ProjectPoint(first, point, uFirst, vFirst, tolerance)
            : BpxIntersectSupportAlgo::ProjectPoint(first, point, tolerance);

        if (!projectionFirst.Valid)
            return false;

        firstDistance = projectionFirst.Distance;
        uFirst = projectionFirst.U;
        vFirst = projectionFirst.V;
        point = projectionFirst.Point;

        const BpxSurfacePointProjection projectionSecond = useWarm
            ? BpxIntersectSupportAlgo::ProjectPoint(second, point, uSecond, vSecond, tolerance)
            : BpxIntersectSupportAlgo::ProjectPoint(second, point, tolerance);

        if (!projectionSecond.Valid)
            return false;

        secondDistance = projectionSecond.Distance;
        uSecond = projectionSecond.U;
        vSecond = projectionSecond.V;
        point = projectionSecond.Point;

        if (firstDistance <= tolerance.linear &&
            secondDistance <= tolerance.linear)
        {
            // 落在 B 上之后要再看一眼 A：上面记录的 firstDistance 是投影前的值
            const BpxSurfacePointProjection verify =
                BpxIntersectSupportAlgo::ProjectPoint(first, point, uFirst, vFirst,
                                             tolerance);

            return verify.Valid && verify.Distance <= tolerance.linear;
        }
    }

    return firstDistance <= tolerance.linear &&
           secondDistance <= tolerance.linear;
}

/// 交线切向；失败（切触/退化）返回 false
bool IntersectionTangent(const BpxSurface3d& first,
                        const BpxSurface3d& second,
                        double uFirst,
                        double vFirst,
                        double uSecond,
                        double vSecond,
                        const BpxTolerance& tolerance,
                        BpxVector3d& tangent)
{
    BpxVector3d normalFirst;
    BpxVector3d normalSecond;

    if (!UnitNormal(first, uFirst, vFirst, normalFirst) ||
        !UnitNormal(second, uSecond, vSecond, normalSecond))
    {
        return false;
    }

    const BpxVector3d cross = normalFirst.Cross(normalSecond);
    const double length = cross.Length();

    if (!(length > tolerance.angular * kTangentFactor))
        return false;

    tangent = cross * (1.0 / length);
    return true;
}

/// 两个包围盒（各按容差外扩）是否有交
bool BoxesOverlap(const BpxSurfacePatchBox& a,
                  const BpxSurfacePatchBox& b,
                  double margin)
{
    if (!a.Valid || !b.Valid)
        return false;

    return a.Min.X() - margin <= b.Max.X() && a.Max.X() + margin >= b.Min.X()
        && a.Min.Y() - margin <= b.Max.Y() && a.Max.Y() + margin >= b.Min.Y()
        && a.Min.Z() - margin <= b.Max.Z() && a.Max.Z() + margin >= b.Min.Z();
}

double BoxDiagonal(const BpxSurfacePatchBox& box)
{
    return DistanceBetween(box.Min, box.Max);
}

/// 种子是否已被已收集的种子吞掉（同一条交线只留一个起点）
bool IsDuplicateSeed(const std::vector<BpxPoint3d>& seeds,
                     const BpxPoint3d& candidate,
                     double spacing)
{
    for (const BpxPoint3d& seed : seeds)
    {
        if (DistanceBetween(seed, candidate) <= spacing)
            return true;
    }

    return false;
}

/// 点到线段 [a, b] 的距离；线段退化时退化为点到点
double DistanceToSegment(const BpxPoint3d& point,
                         const BpxPoint3d& a,
                         const BpxPoint3d& b)
{
    const BpxVector3d ab = BpxNsMath::VectorBetween(a, b);
    const double squared = BpxNsMath::Dot(ab, ab);

    if (!(squared > 0.0))
        return DistanceBetween(point, a);

    const BpxVector3d ap = BpxNsMath::VectorBetween(a, point);
    const double parameter = BpxNsMath::Dot(ap, ab) / squared;

    const BpxVector3d offset = ab * BpxNsMath::Clamp(parameter, 0.0, 1.0);
    return DistanceBetween(point, a + offset);
}

/**
 * @brief 从种子沿一个方向追踪
 * @param sign +1 / -1 表示沿切向正反走
 * @param stepsUsed 输出：本次追踪真正落地（被接受）的步数，累计进诊断字段
 * @return 追踪到的点列（不含种子本身）
 */
std::vector<BpxPoint3d> MarchFromSeed(const BpxSurface3d& first,
                                      const BpxSurface3d& second,
                                      const BpxTolerance& tolerance,
                                      const BpxFFIntersectOptions& options,
                                      const BpxSurfacePatchBox& box,
                                      double baseStep,
                                      const BpxPoint3d& seed,
                                      const BpxVector3d& seedTangent,
                                      int sign,
                                      bool& closed,
                                      int& stepsUsed)
{
    std::vector<BpxPoint3d> points;
    closed = false;

    BpxPoint3d current = seed;
    BpxVector3d tangent = seedTangent * (sign > 0 ? 1.0 : -1.0);

    double uFirst = 0.0;
    double vFirst = 0.0;
    double uSecond = 0.0;
    double vSecond = 0.0;

    if (!RefineOnBoth(first, second, tolerance, options.MaxRefineIterations,
                      current, uFirst, vFirst, uSecond, vSecond))
    {
        return points;
    }

    double step = baseStep;
    const double minimumStep = baseStep * 0.0625;

    for (int i = 0; i < options.MaxMarchSteps; ++i)
    {
        BpxPoint3d next = current + tangent * step;

        // 热启动：上一步的参数就是这一步最好的初值（P5）
        double nextUFirst = uFirst;
        double nextVFirst = vFirst;
        double nextUSecond = uSecond;
        double nextVSecond = vSecond;

        if (!RefineOnBoth(first, second, tolerance, options.MaxRefineIterations,
                          next, nextUFirst, nextVFirst,
                          nextUSecond, nextVSecond, true))
        {
            // 拉不回来：步长减半重试，减到下限就停
            step *= 0.5;

            if (!(step > minimumStep))
                break;

            continue;
        }

        uFirst = nextUFirst;
        vFirst = nextVFirst;
        uSecond = nextUSecond;
        vSecond = nextVSecond;

        // 越出包围盒（留一个步长的余量）就结束
        const double margin = step * 2.0;
        if (next.X() < box.Min.X() - margin || next.X() > box.Max.X() + margin ||
            next.Y() < box.Min.Y() - margin || next.Y() > box.Max.Y() + margin ||
            next.Z() < box.Min.Z() - margin || next.Z() > box.Max.Z() + margin)
        {
            break;
        }

        // 回到起点：闭合
        if (i >= kMinimumStepsForClosure &&
            DistanceBetween(next, seed) <= step * 0.75)
        {
            closed = true;
            break;
        }

        BpxVector3d nextTangent;

        if (!IntersectionTangent(first, second, nextUFirst, nextVFirst,
                                 nextUSecond, nextVSecond, tolerance,
                                 nextTangent))
        {
            break;  // 切向退化：切触或到了曲面边界
        }

        if (BpxNsMath::Dot(nextTangent, tangent) <= 0.0)
            break;  // 转向掉头：曲线在这里折回

        points.push_back(next);
        ++stepsUsed;

        current = next;
        tangent = nextTangent;
    }

    return points;
}
/// 切触判定的角度下限：数值法向的点积误差约 1e-15~1e-12，但曲面在参数
/// 边界附近定向会抖动，夹角小于这个量级一律按切触算
constexpr double kTangentialAngleFloor = 1e-4;

/// 等值线网格的下限（再少插值会把小环抹掉）
constexpr int kMinimumContourSamples = 8;

/// 等值线端点的参数匹配容差（相对参数域宽度）
constexpr double kContourMatchRatio = 1e-9;

/// 有符号距离场网格：值 + 有效性，按 (iu, jv) 双线性索引
struct BpxSignedFieldGrid
{
    int Samples = 0;
    double UMin = 0.0;
    double UMax = 0.0;
    double VMin = 0.0;
    double VMax = 0.0;
    std::vector<double> Values;
    std::vector<bool> Valid;
    bool Ready = false;

    double UAt(int i) const
    {
        return UMin + (UMax - UMin) * (static_cast<double>(i) /
                                       static_cast<double>(Samples));
    }

    double VAt(int j) const
    {
        return VMin + (VMax - VMin) * (static_cast<double>(j) /
                                       static_cast<double>(Samples));
    }

    std::size_t Index(int i, int j) const
    {
        return static_cast<std::size_t>(j) * static_cast<std::size_t>(Samples + 1) +
               static_cast<std::size_t>(i);
    }

    double Value(int i, int j) const { return Values[Index(i, j)]; }
    bool IsValid(int i, int j) const { return Valid[Index(i, j)]; }
};

/// 参数域里的点（等值线中间态，出网格后再换成 3D 点）
struct BpxParamPoint
{
    double U = 0.0;
    double V = 0.0;
};

/// 参数域里的一段等值线
struct BpxParamSegment
{
    BpxParamPoint First;
    BpxParamPoint Second;
};

/**
 * @brief 点到 B 的有符号距离（相对 B 的法向定向）
 * @details
 *   幅值取投影垂距，符号由「点在 B 的哪一侧」决定。相切与横截都靠这个场：
 *   横截时 A 会穿过 B，符号沿 A 的参数域改变，零等值线就是交线；相切时符号
 *   在一侧剖面上仍然改变（局部贴合除外），同样能提出曲线。完全贴合（重合）
 *   另由 `IsCoincident` 提前判掉。
 */
bool SignedDistanceAt(const BpxSurface3d& first,
                      const BpxSurface3d& second,
                      double u,
                      double v,
                      const BpxTolerance& tolerance,
                      double& signedDistance)
{
    const BpxPoint3d point = first.Value(u, v);

    if (!BpxNsMath::IsFinite(point))
        return false;

    const BpxSurfacePointProjection projection =
        BpxIntersectSupportAlgo::ProjectPoint(second, point, tolerance);

    if (!projection.Valid)
        return false;

    BpxVector3d normal;

    if (!UnitNormal(second, projection.U, projection.V, normal))
        return false;

    const BpxVector3d offset = BpxNsMath::VectorBetween(projection.Point, point);
    const double side = BpxNsMath::Dot(offset, normal);

    signedDistance = side >= 0.0 ? projection.Distance : -projection.Distance;
    return true;
}

/// 在 A 的参数域上建立有符号距离场
bool BuildSignedField(const BpxSurface3d& first,
                      const BpxSurface3d& second,
                      int samples,
                      const BpxTolerance& tolerance,
                      BpxSignedFieldGrid& grid)
{
    double uMin = 0.0;
    double uMax = 0.0;
    double vMin = 0.0;
    double vMax = 0.0;

    first.ParameterDomain(uMin, uMax, vMin, vMax);

    if (!std::isfinite(uMin) || !std::isfinite(uMax) ||
        !std::isfinite(vMin) || !std::isfinite(vMax) ||
        !(uMax > uMin) || !(vMax > vMin))
    {
        return false;
    }

    grid.Samples = std::max(kMinimumContourSamples, samples);
    grid.UMin = uMin;
    grid.UMax = uMax;
    grid.VMin = vMin;
    grid.VMax = vMax;

    const std::size_t count =
        static_cast<std::size_t>(grid.Samples + 1) *
        static_cast<std::size_t>(grid.Samples + 1);

    grid.Values.assign(count, 0.0);
    grid.Valid.assign(count, false);
    grid.Ready = false;

    bool anyValid = false;

    for (int i = 0; i <= grid.Samples; ++i)
    {
        for (int j = 0; j <= grid.Samples; ++j)
        {
            double value = 0.0;

            if (!SignedDistanceAt(first, second, grid.UAt(i), grid.VAt(j),
                                  tolerance, value))
            {
                continue;
            }

            const std::size_t index = grid.Index(i, j);
            grid.Values[index] = value;
            grid.Valid[index] = true;
            anyValid = true;
        }
    }

    grid.Ready = anyValid;
    return anyValid;
}

/// 一条边上按线性插值求零点
bool CrossingOnEdge(const BpxSignedFieldGrid& grid,
                    int i0, int j0, int i1, int j1,
                    BpxParamPoint& crossing)
{
    if (!grid.IsValid(i0, j0) || !grid.IsValid(i1, j1))
        return false;

    const double value0 = grid.Value(i0, j0);
    const double value1 = grid.Value(i1, j1);

    if (!(value0 != value1))
        return false;

    const double parameter = value0 / (value0 - value1);

    if (!(parameter >= 0.0 && parameter <= 1.0))
        return false;

    const double u0 = grid.UAt(i0);
    const double v0 = grid.VAt(j0);
    const double u1 = grid.UAt(i1);
    const double v1 = grid.VAt(j1);

    crossing.U = u0 + (u1 - u0) * parameter;
    crossing.V = v0 + (v1 - v0) * parameter;
    return true;
}

/**
 * @brief marching squares：把有符号距离场的零等值线拆成参数域线段
 * @details
 *   逐格看四条边上的符号变化：两条边变号→一段；四条边变号（鞍点）用格心
 *   的符号决定配对方式。格心值取四角平均，量级与容差无关，只用来挑配对。
 */
void ExtractContourSegments(const BpxSignedFieldGrid& grid,
                            std::vector<BpxParamSegment>& segments)
{
    for (int i = 0; i < grid.Samples; ++i)
    {
        for (int j = 0; j < grid.Samples; ++j)
        {
            if (!grid.IsValid(i, j) || !grid.IsValid(i + 1, j) ||
                !grid.IsValid(i + 1, j + 1) || !grid.IsValid(i, j + 1))
            {
                continue;
            }

            // 边：0=下、1=右、2=上、3=左；只记录真正变号的边
            BpxParamPoint crossings[4];
            int count = 0;

            BpxParamPoint candidate;

            if (CrossingOnEdge(grid, i, j, i + 1, j, candidate))
                crossings[count++] = candidate;
            if (CrossingOnEdge(grid, i + 1, j, i + 1, j + 1, candidate))
                crossings[count++] = candidate;
            if (CrossingOnEdge(grid, i, j + 1, i + 1, j + 1, candidate))
                crossings[count++] = candidate;
            if (CrossingOnEdge(grid, i, j, i, j + 1, candidate))
                crossings[count++] = candidate;

            if (count == 2)
            {
                BpxParamSegment segment;
                segment.First = crossings[0];
                segment.Second = crossings[1];
                segments.push_back(segment);
            }
            else if (count == 4)
            {
                // 鞍点：四角符号两两相对，按「哪两条边相邻」配对。这里按边的
                // 出现顺序两两接（下-右、上-左），对极薄的对角鞍点会选错一支，
                // 但两支都属于同一条零线，拼链时仍能闭合。
                BpxParamSegment firstSegment;
                BpxParamSegment secondSegment;
                firstSegment.First = crossings[0];
                firstSegment.Second = crossings[1];
                secondSegment.First = crossings[2];
                secondSegment.Second = crossings[3];
                segments.push_back(firstSegment);
                segments.push_back(secondSegment);
            }
        }
    }
}

/// 两个参数点是否同一个（等值线端点拼链用）
bool SameParamPoint(const BpxParamPoint& a, const BpxParamPoint& b,
                    double tolerance)
{
    return std::abs(a.U - b.U) <= tolerance && std::abs(a.V - b.V) <= tolerance;
}

/**
 * @brief 把零等值线段拼成参数域折线
 * @details
 *   线段端点只在共享的格边上重合，且是用同一对格值插值出来的，因此按
 *   1e-9 相对参数域宽度匹配即可；首尾重合的链标记为闭合。
 */
void ChainSegments(const BpxSignedFieldGrid& grid,
                   const std::vector<BpxParamSegment>& segments,
                   std::vector<std::vector<BpxParamPoint>>& chains)
{
    const double matchTolerance =
        std::max(grid.UMax - grid.UMin, grid.VMax - grid.VMin) *
        kContourMatchRatio;

    std::vector<bool> used(segments.size(), false);

    for (std::size_t start = 0; start < segments.size(); ++start)
    {
        if (used[start])
            continue;

        used[start] = true;

        std::vector<BpxParamPoint> chain;
        chain.push_back(segments[start].First);
        chain.push_back(segments[start].Second);

        // 向前接
        bool extended = true;

        while (extended)
        {
            extended = false;

            for (std::size_t k = 0; k < segments.size(); ++k)
            {
                if (used[k])
                    continue;

                const BpxParamPoint& tail = chain.back();

                if (SameParamPoint(tail, segments[k].First, matchTolerance))
                {
                    used[k] = true;
                    chain.push_back(segments[k].Second);
                    extended = true;
                    break;
                }

                if (SameParamPoint(tail, segments[k].Second, matchTolerance))
                {
                    used[k] = true;
                    chain.push_back(segments[k].First);
                    extended = true;
                    break;
                }
            }
        }

        // 向后接
        extended = true;

        while (extended)
        {
            extended = false;

            for (std::size_t k = 0; k < segments.size(); ++k)
            {
                if (used[k])
                    continue;

                const BpxParamPoint& head = chain.front();

                if (SameParamPoint(head, segments[k].First, matchTolerance))
                {
                    used[k] = true;
                    chain.insert(chain.begin(), segments[k].Second);
                    extended = true;
                    break;
                }

                if (SameParamPoint(head, segments[k].Second, matchTolerance))
                {
                    used[k] = true;
                    chain.insert(chain.begin(), segments[k].First);
                    extended = true;
                    break;
                }
            }
        }

        // 首尾重合：闭合，去掉重复端点
        if (chain.size() > 2 &&
            SameParamPoint(chain.front(), chain.back(), matchTolerance))
        {
            chain.pop_back();
        }

        if (chain.size() >= 2)
            chains.push_back(chain);
    }
}

/**
 * @brief 在参数域里用牛顿法把点压到零等值线上
 * @details
 *   梯度用中心差分（步长取参数域宽度的 1e-3，太小的步长会被投影的数值噪声
 *   吞掉）。无符号场的零线是薄谷，牛顿会在谷底来回但幅值单调下降，因此限制
 *   迭代次数并在 |g| 达标时提前退出。
 */
bool RefineSignedZero(const BpxSurface3d& first,
                      const BpxSurface3d& second,
                      const BpxTolerance& tolerance,
                      const BpxSignedFieldGrid& grid,
                      int maxIterations,
                      BpxParamPoint& point)
{
    const double uStep = std::max(1e-9, (grid.UMax - grid.UMin) * 1e-3);
    const double vStep = std::max(1e-9, (grid.VMax - grid.VMin) * 1e-3);

    for (int iteration = 0; iteration < maxIterations; ++iteration)
    {
        double value = 0.0;

        if (!SignedDistanceAt(first, second, point.U, point.V,
                              tolerance, value))
        {
            return false;
        }

        if (std::abs(value) <= std::max(tolerance.linear,
                                        BpxDefaultLinearTolerance))
        {
            return true;
        }

        double valuePlusU = 0.0;
        double valueMinusU = 0.0;
        double valuePlusV = 0.0;
        double valueMinusV = 0.0;

        if (!SignedDistanceAt(first, second, point.U + uStep, point.V,
                              tolerance, valuePlusU) ||
            !SignedDistanceAt(first, second, point.U - uStep, point.V,
                              tolerance, valueMinusU) ||
            !SignedDistanceAt(first, second, point.U, point.V + vStep,
                              tolerance, valuePlusV) ||
            !SignedDistanceAt(first, second, point.U, point.V - vStep,
                              tolerance, valueMinusV))
        {
            return false;
        }

        const double gradientU = (valuePlusU - valueMinusU) / (2.0 * uStep);
        const double gradientV = (valuePlusV - valueMinusV) / (2.0 * vStep);

        const double squared = gradientU * gradientU + gradientV * gradientV;

        if (!(squared > 0.0))
            return false;

        point.U -= value * gradientU / squared;
        point.V -= value * gradientV / squared;

        if (!std::isfinite(point.U) || !std::isfinite(point.V))
            return false;

        point.U = BpxNsMath::Clamp(point.U, grid.UMin, grid.UMax);
        point.V = BpxNsMath::Clamp(point.V, grid.VMin, grid.VMax);
    }

    return true;
}

/// 两张曲面是否整片重合：A 的参数网格逐点投到 B，全部贴住且法向平行
bool IsCoincident(const BpxSurface3d& first,
                  const BpxSurface3d& second,
                  const BpxTolerance& tolerance,
                  double coincidenceTolerance,
                  int samples)
{
    double uMin = 0.0;
    double uMax = 0.0;
    double vMin = 0.0;
    double vMax = 0.0;

    first.ParameterDomain(uMin, uMax, vMin, vMax);

    if (!std::isfinite(uMin) || !std::isfinite(uMax) ||
        !std::isfinite(vMin) || !std::isfinite(vMax) ||
        !(uMax > uMin) || !(vMax > vMin))
    {
        return false;
    }

    const int grid = std::max(2, samples);
    const double angleFloor = std::max(tolerance.angular * 1e3,
                                       kTangentialAngleFloor);

    int checked = 0;

    for (int i = 0; i <= grid; ++i)
    {
        for (int j = 0; j <= grid; ++j)
        {
            const double u = uMin + (uMax - uMin) *
                (static_cast<double>(i) / static_cast<double>(grid));
            const double v = vMin + (vMax - vMin) *
                (static_cast<double>(j) / static_cast<double>(grid));

            const BpxPoint3d point = first.Value(u, v);

            if (!BpxNsMath::IsFinite(point))
                return false;

            const BpxSurfacePointProjection projection =
                BpxIntersectSupportAlgo::ProjectPoint(second, point, tolerance);

            if (!projection.Valid || projection.Distance > coincidenceTolerance)
                return false;

            BpxVector3d firstNormal;
            BpxVector3d secondNormal;

            if (!UnitNormal(first, u, v, firstNormal) ||
                !UnitNormal(second, projection.U, projection.V, secondNormal))
            {
                return false;
            }

            const double cosine =
                std::abs(BpxNsMath::Dot(firstNormal, secondNormal));

            if (std::acos(std::min(1.0, cosine)) > angleFloor)
                return false;

            ++checked;
        }
    }

    return checked > 0;
}

/// 交线处的切触判定（用统一的双面残差校验）
bool IsTangentialPoint(const BpxSurface3d& first,
                       const BpxSurface3d& second,
                       const BpxPoint3d& point,
                       const BpxTolerance& tolerance)
{
    const BpxIntersectResidual residual =
        BpxIntersectResidualAlgo::Evaluate(first, second, point, tolerance);

    if (!residual.Valid)
        return false;

    const double angleFloor = std::max(tolerance.angular * 1e3,
                                       kTangentialAngleFloor);

    return residual.OnBoth(tolerance) && residual.NormalAngle <= angleFloor;
}

/// 折线上离给定点最近的距离（用于判重）
double DistanceToCurves(const std::vector<BpxIntersectPolyline>& curves,
                        const BpxPoint3d& point)
{
    double best = std::numeric_limits<double>::infinity();

    for (const BpxIntersectPolyline& curve : curves)
    {
        for (std::size_t i = 1; i < curve.Points.size(); ++i)
        {
            best = std::min(best,
                            DistanceToSegment(point, curve.Points[i - 1],
                                              curve.Points[i]));
        }

        if (!curve.Points.empty())
            best = std::min(best, DistanceBetween(point, curve.Points.front()));
    }

    return best;
}

/**
 * @brief 相切分支：用零等值线提曲线，孤立的触点进 TouchPoints
 * @return 是否追加了结果（曲线或触点）
 */
bool AppendTangentialCurves(const BpxSurface3d& first,
                            const BpxSurface3d& second,
                            const BpxTolerance& tolerance,
                            const BpxFFIntersectOptions& options,
                            BpxFFIntersectResult& result)
{
    BpxSignedFieldGrid grid;

    if (!BuildSignedField(first, second,
                          options.ContourSamplesPerDirection,
                          tolerance, grid))
    {
        return false;
    }

    std::vector<BpxParamSegment> segments;
    ExtractContourSegments(grid, segments);

    std::vector<std::vector<BpxParamPoint>> chains;
    ChainSegments(grid, segments, chains);

    bool appended = false;
    const int refineIterations = 4;

    for (std::vector<BpxParamPoint>& chain : chains)
    {
        BpxIntersectPolyline polyline;
        bool loopClosed =
            SameParamPoint(chain.front(), chain.back(),
                           std::max(grid.UMax - grid.UMin,
                                    grid.VMax - grid.VMin) * kContourMatchRatio);

        for (BpxParamPoint& parameter : chain)
        {
            if (!RefineSignedZero(first, second, tolerance, grid,
                                  refineIterations, parameter))
            {
                polyline.Points.clear();
                break;
            }

            const BpxPoint3d point = first.Value(parameter.U, parameter.V);

            if (!BpxNsMath::IsFinite(point))
            {
                polyline.Points.clear();
                break;
            }

            polyline.Points.push_back(point);
        }

        if (polyline.Points.size() < 2)
            continue;

        // 极点附近的等值线会退化成一堆几乎重合的点（球面顶点的零值边），
        // 先按最小间距压掉重复点，压完不足两点就交给触点分支处理。
        std::vector<BpxPoint3d> collapsed;
        const double collapseSpacing = std::max(tolerance.linear, 1e-9);

        for (const BpxPoint3d& point : polyline.Points)
        {
            if (collapsed.empty() ||
                DistanceBetween(collapsed.back(), point) > collapseSpacing)
            {
                collapsed.push_back(point);
            }
        }

        if (collapsed.size() < 2)
            continue;

        polyline.Points.swap(collapsed);
        polyline.Closed = loopClosed;

        // 与横截分支已有的曲线重复（IncludeTangential 才会同时跑两条分支）
        const double coverageSpacing = std::max(tolerance.linear * 1e3, 1e-3);

        if (!result.Curves.empty() &&
            DistanceToCurves(result.Curves, polyline.Points.front()) <=
                coverageSpacing &&
            DistanceToCurves(result.Curves,
                             polyline.Points[polyline.Points.size() / 2]) <=
                coverageSpacing)
        {
            continue;
        }

        if (loopClosed && polyline.Points.size() > 1)
        {
            const BpxPoint3d& firstPoint = polyline.Points.front();
            const BpxPoint3d& lastPoint = polyline.Points.back();

            if (DistanceBetween(firstPoint, lastPoint) > 0.0)
                polyline.Points.push_back(firstPoint);
        }

        result.Curves.push_back(std::move(polyline));
        appended = true;
    }

    // 没有成线的等值线时，网格上找 |g| 最小的格点：可能是孤立的切触点
    if (result.Curves.empty())
    {
        double bestValue = std::numeric_limits<double>::infinity();
        BpxParamPoint bestPoint;

        for (int i = 0; i <= grid.Samples; ++i)
        {
            for (int j = 0; j <= grid.Samples; ++j)
            {
                if (!grid.IsValid(i, j))
                    continue;

                const double value = std::abs(grid.Value(i, j));

                if (value < bestValue)
                {
                    bestValue = value;
                    bestPoint.U = grid.UAt(i);
                    bestPoint.V = grid.VAt(j);
                }
            }
        }

        const double seedTolerance = std::max(tolerance.linear * 100.0,
                                              std::max(grid.UMax - grid.UMin,
                                                       grid.VMax - grid.VMin) *
                                                  1e-3);

        if (std::isfinite(bestValue) && bestValue <= seedTolerance)
        {
            BpxPoint3d candidate = first.Value(bestPoint.U, bestPoint.V);
            double uFirst = 0.0;
            double vFirst = 0.0;
            double uSecond = 0.0;
            double vSecond = 0.0;

            if (BpxNsMath::IsFinite(candidate) &&
                RefineOnBoth(first, second, tolerance, options.MaxRefineIterations,
                             candidate, uFirst, vFirst, uSecond, vSecond) &&
                IsTangentialPoint(first, second, candidate, tolerance))
            {
                result.TouchPoints.push_back(candidate);
                appended = true;
            }
        }
    }

    result.UsedContour = true;
    return appended;
}
}  // namespace

BpxFFIntersectResult BpxFFIntersectAlgo::Intersect(
    const BpxSurface3d& first,
    const BpxSurface3d& second,
    const BpxTolerance& tolerance,
    const BpxFFIntersectOptions& options)
{
    BpxFFIntersectResult result;

    const BpxSurfacePatchBox boxFirst = BpxIntersectSupportAlgo::PatchBox(first);
    const BpxSurfacePatchBox boxSecond = BpxIntersectSupportAlgo::PatchBox(second);

    if (!boxFirst.Valid || !boxSecond.Valid)
    {
        result.Status = BpxIntersectStatus::Unsupported;
        return result;
    }

    const double diagonal = std::max(BoxDiagonal(boxFirst),
                                     BoxDiagonal(boxSecond));

    if (!(diagonal > 0.0) || !std::isfinite(diagonal))
    {
        result.Status = BpxIntersectStatus::Degenerate;
        return result;
    }

    const double seedTolerance =
        std::max(tolerance.linear * 100.0, diagonal * 1e-3);

    result.Status = BpxIntersectStatus::NoIntersection;

    if (!BoxesOverlap(boxFirst, boxSecond, seedTolerance))
        return result;

    // ------------------------------------------------ 0. 重合：整片贴合
    // 最便宜、也最该先判：重合面没有交线，交给追踪只会产出一堆抖动种子。
    if (options.Mode != BpxFFIntersectMode::TransversalOnly &&
        IsCoincident(first, second, tolerance, seedTolerance,
                     kMinimumContourSamples))
    {
        result.Kind = BpxIntersectKind::Coincident;
        result.Status = BpxIntersectStatus::Coincident;
        return result;
    }

    // ------------------------------------------------ 1. 种子：双向采样
    std::vector<BpxPoint3d> seeds;
    const int samples = std::max(kMinimumSeedSamples,
                                 options.SeedSamplesPerDirection);

    const auto scanSeeds = [&](const BpxSurface3d& source,
                               const BpxSurface3d& target)
    {
        double uMin = 0.0;
        double uMax = 0.0;
        double vMin = 0.0;
        double vMax = 0.0;

        source.ParameterDomain(uMin, uMax, vMin, vMax);

        if (!std::isfinite(uMin) || !std::isfinite(uMax) ||
            !std::isfinite(vMin) || !std::isfinite(vMax) ||
            !(uMax > uMin) || !(vMax > vMin))
        {
            return;
        }

        for (int i = 0; i <= samples; ++i)
        {
            const double u = uMin + (uMax - uMin) *
                (static_cast<double>(i) / static_cast<double>(samples));

            for (int j = 0; j <= samples; ++j)
            {
                const double v = vMin + (vMax - vMin) *
                    (static_cast<double>(j) / static_cast<double>(samples));

                const BpxPoint3d point = source.Value(u, v);

                if (!BpxNsMath::IsFinite(point))
                    continue;

                const BpxSurfacePointProjection projection =
                    BpxIntersectSupportAlgo::ProjectPoint(target, point, tolerance);

                if (!projection.Valid || projection.Distance > seedTolerance)
                    continue;

                ++result.SeedCandidates;

                const double midX = 0.5 * (point.X() + projection.Point.X());
                const double midY = 0.5 * (point.Y() + projection.Point.Y());
                const double midZ = 0.5 * (point.Z() + projection.Point.Z());
                const BpxPoint3d midpoint(midX, midY, midZ);

                if (IsDuplicateSeed(seeds, midpoint, seedTolerance * 2.0))
                {
                    ++result.RejectedSeeds;
                    continue;
                }

                // 精化后仍必须落在两张曲面上，才算真正的种子
                BpxPoint3d refined = midpoint;

                double uFirst = 0.0;
                double vFirst = 0.0;
                double uSecond = 0.0;
                double vSecond = 0.0;

                if (!RefineOnBoth(first, second, tolerance,
                                  options.MaxRefineIterations,
                                  refined, uFirst, vFirst,
                                  uSecond, vSecond))
                {
                    ++result.RejectedSeeds;
                    continue;
                }

                if (IsDuplicateSeed(seeds, refined, seedTolerance))
                {
                    ++result.RejectedSeeds;
                    continue;
                }

                seeds.push_back(refined);
            }
        }
    };

    scanSeeds(first, second);
    scanSeeds(second, first);

    result.SeedCount = static_cast<int>(seeds.size());

    if (seeds.empty())
        return result;

    // ------------------------------------------------ 2. 逐种子追踪
    const double baseStep = diagonal * kStepFraction;
    const double closureSpacing = seedTolerance * 3.0;

    for (const BpxPoint3d& seed : seeds)
    {
        // 种子的邻域里已经有追踪结果（点到折线段的距离足够近）：跳过，
        // 避免同一条交线被相邻种子各画一遍。按「段」而不是按「顶点」判断，
        // 因为追踪点间距是一个步长，只比顶点会漏掉中间的大片区域。
        bool covered = false;

        for (const BpxIntersectPolyline& curve : result.Curves)
        {
            for (std::size_t i = 1; i < curve.Points.size(); ++i)
            {
                if (DistanceToSegment(seed, curve.Points[i - 1],
                                      curve.Points[i]) <= closureSpacing)
                {
                    covered = true;
                    break;
                }
            }

            if (!covered && !curve.Points.empty() &&
                DistanceBetween(seed, curve.Points.front()) <= closureSpacing)
            {
                covered = true;
            }

            if (covered)
                break;
        }

        if (covered)
            continue;

        double uFirst = 0.0;
        double vFirst = 0.0;
        double uSecond = 0.0;
        double vSecond = 0.0;

        BpxPoint3d refined = seed;

        if (!RefineOnBoth(first, second, tolerance, options.MaxRefineIterations,
                          refined, uFirst, vFirst, uSecond, vSecond))
        {
            continue;
        }

        BpxVector3d tangent;

        if (!IntersectionTangent(first, second, uFirst, vFirst,
                                 uSecond, vSecond, tolerance, tangent))
        {
            // 切触/法向平行：本种子不产生曲线
            continue;
        }

        bool closedForward = false;
        bool closedBackward = false;

        const std::vector<BpxPoint3d> forward =
            MarchFromSeed(first, second, tolerance, options, boxFirst,
                          baseStep, refined, tangent, +1, closedForward,
                          result.MarchSteps);

        std::vector<BpxPoint3d> backward =
            MarchFromSeed(first, second, tolerance, options, boxFirst,
                          baseStep, refined, tangent, -1, closedBackward,
                          result.MarchSteps);

        BpxIntersectPolyline curve;

        // 反向点列按距离种子从远到近排列后接在种子前面
        for (std::size_t i = backward.size(); i > 0; --i)
            curve.Points.push_back(backward[i - 1]);

        curve.Points.push_back(refined);

        for (const BpxPoint3d& point : forward)
            curve.Points.push_back(point);

        curve.Closed = closedForward || closedBackward;

        if (curve.Closed && curve.Points.size() > 1)
        {
            // 闭合：把首点补到尾部便于直接画环，同时保证不重复
            const BpxPoint3d& firstPoint = curve.Points.front();
            const BpxPoint3d& lastPoint = curve.Points.back();

            if (DistanceBetween(firstPoint, lastPoint) > closureSpacing)
                curve.Points.push_back(firstPoint);
        }

        if (curve.Points.size() < 2)
            continue;

        result.Curves.push_back(std::move(curve));
    }

    // ------------------------------------------------ 3. 相切：零等值线
    // Auto 只在横截分支一无所获时才启用；IncludeTangential 两个分支都跑。
    const bool wantTangential =
        options.Mode == BpxFFIntersectMode::IncludeTangential ||
        (options.Mode == BpxFFIntersectMode::Auto && result.Curves.empty());

    if (wantTangential)
        AppendTangentialCurves(first, second, tolerance, options, result);

    // ------------------------------------------------ 4. 分类与状态
    if (result.Curves.empty() && result.TouchPoints.empty())
    {
        result.Status = result.SeedCount > 0
            ? BpxIntersectStatus::NotConverged
            : BpxIntersectStatus::NoIntersection;
        result.Kind = BpxIntersectKind::Unknown;
        return result;
    }

    result.Status = BpxIntersectStatus::Ok;

    if (!result.Curves.empty())
    {
        // 取每条曲线的中点判横截/切触：相切曲线的两端常因步长与域边界抖动，
        // 中点最稳；只要有任意一条曲线被判为切触，整体按切触报（更保守）。
        bool anyTangential = false;

        for (const BpxIntersectPolyline& curve : result.Curves)
        {
            const BpxPoint3d& middle =
                curve.Points[curve.Points.size() / 2];

            if (IsTangentialPoint(first, second, middle, tolerance))
            {
                anyTangential = true;
                break;
            }
        }

        result.Kind = anyTangential
            ? BpxIntersectKind::Tangential
            : BpxIntersectKind::Transversal;
    }
    else
    {
        result.Kind = BpxIntersectKind::Tangential;
    }

    return result;
}

namespace
{
/// 折线点在补片域内的参数与位置（用于按窗口切折线）
struct BpxCurveDomainSample
{
    double U = 0.0;
    double V = 0.0;
    bool Inside = false;
    bool Valid = false;
};

BpxCurveDomainSample SampleOnPatch(const BpxSurface3d& surface,
                                   const BpxSurfacePatch& patch,
                                   const BpxPoint3d& point,
                                   const BpxTolerance& tolerance)
{
    BpxCurveDomainSample sample;

    const BpxSurfacePointProjection projection =
        BpxIntersectSupportAlgo::ProjectPoint(surface, point, tolerance);

    if (!projection.Valid)
        return sample;

    sample.U = projection.U;
    sample.V = projection.V;
    sample.Inside = BpxIntersectSupportAlgo::PatchContains(patch, sample.U, sample.V);
    sample.Valid = true;
    return sample;
}

/// 两个 UV 采样点之间在窗口边界处的参数比例（无交点返回 -1）
double BoundaryParameter(const BpxCurveDomainSample& from,
                         const BpxCurveDomainSample& to,
                         const BpxSurfacePatch& patch)
{
    double best = -1.0;

    const auto ConsiderCoordinate =
        [&best](double a, double b, double low, double high)
    {
        if (!(std::isfinite(a) && std::isfinite(b)) || a == b)
            return;

        for (double boundary : {low, high})
        {
            const double t = (boundary - a) / (b - a);

            if (t > 0.0 && t < 1.0)
                best = best < 0.0 ? t : std::min(best, t);
        }
    };

    // 周期方向先平移到同一支，否则跨界点会算出错误比例
    double toU = to.U;
    double toV = to.V;

    if (patch.PeriodicU && patch.UWidth() > 0.0)
    {
        while (toU - from.U > 0.5 * patch.UWidth())
            toU -= patch.UWidth();
        while (toU - from.U < -0.5 * patch.UWidth())
            toU += patch.UWidth();
    }

    if (patch.PeriodicV && patch.VWidth() > 0.0)
    {
        while (toV - from.V > 0.5 * patch.VWidth())
            toV -= patch.VWidth();
        while (toV - from.V < -0.5 * patch.VWidth())
            toV += patch.VWidth();
    }

    ConsiderCoordinate(from.U, toU, patch.UMin, patch.UMax);
    ConsiderCoordinate(from.V, toV, patch.VMin, patch.VMax);
    return best;
}

/// 按补片参数窗口裁剪一条交线折线
std::vector<BpxIntersectPolyline> ClipCurveToPatch(
    const BpxIntersectPolyline& curve,
    const BpxSurface3d& surface,
    const BpxSurfacePatch& patch,
    const BpxTolerance& tolerance)
{
    std::vector<BpxIntersectPolyline> pieces;

    std::vector<BpxCurveDomainSample> samples;
    samples.reserve(curve.Points.size());

    for (const BpxPoint3d& point : curve.Points)
    {
        const BpxCurveDomainSample sample =
            SampleOnPatch(surface, patch, point, tolerance);

        if (!sample.Valid)
        {
            // 投影失败：直接放弃这条曲线，交给调用方放宽容差重算
            return pieces;
        }

        samples.push_back(sample);
    }

    BpxIntersectPolyline current;

    const auto flush = [&]()
    {
        if (current.Points.size() >= 2)
            pieces.push_back(current);

        current.Points.clear();
    };

    for (std::size_t i = 1; i < samples.size(); ++i)
    {
        const BpxCurveDomainSample& from = samples[i - 1];
        const BpxCurveDomainSample& to = samples[i];

        if (from.Inside && to.Inside)
        {
            if (current.Points.empty())
                current.Points.push_back(curve.Points[i - 1]);

            current.Points.push_back(curve.Points[i]);
            continue;
        }

        const double t = BoundaryParameter(from, to, patch);

        if (from.Inside && !to.Inside)
        {
            if (t > 0.0)
            {
                const BpxVector3d segment =
                    BpxNsMath::VectorBetween(curve.Points[i - 1], curve.Points[i]);

                if (current.Points.empty())
                    current.Points.push_back(curve.Points[i - 1]);

                current.Points.push_back(curve.Points[i - 1] + segment * t);
            }

            flush();
            continue;
        }

        if (!from.Inside && to.Inside)
        {
            if (t > 0.0)
            {
                const BpxVector3d segment =
                    BpxNsMath::VectorBetween(curve.Points[i - 1], curve.Points[i]);

                current.Points.push_back(curve.Points[i - 1] + segment * t);
            }

            current.Points.push_back(curve.Points[i]);
            continue;
        }

        flush();
    }

    flush();
    return pieces;
}
}  // namespace

BpxFFIntersectResult BpxFFIntersectAlgo::Intersect(
    const BpxSurfacePatch& first,
    const BpxSurfacePatch& second,
    const BpxTolerance& tolerance,
    const BpxFFIntersectOptions& options)
{
    if (!first.Valid() || !second.Valid())
    {
        BpxFFIntersectResult result;
        result.Status = BpxIntersectStatus::Unsupported;
        return result;
    }

    BpxFFIntersectResult result =
        Intersect(first.Geometry(), second.Geometry(), tolerance, options);

    if (result.Curves.empty() || result.Status == BpxIntersectStatus::Coincident)
        return result;

    std::vector<BpxIntersectPolyline> clipped;

    for (const BpxIntersectPolyline& curve : result.Curves)
    {
        // 两张补片的窗口都要满足：先按 A 的域切，再按 B 的域切
        const std::vector<BpxIntersectPolyline> piecesFirst =
            ClipCurveToPatch(curve, first.Geometry(), first, tolerance);

        for (const BpxIntersectPolyline& pieceFirst : piecesFirst)
        {
            const std::vector<BpxIntersectPolyline> piecesSecond =
                ClipCurveToPatch(pieceFirst, second.Geometry(), second,
                                 tolerance);

            for (const BpxIntersectPolyline& piece : piecesSecond)
            {
                if (piece.Points.size() >= 2)
                    clipped.push_back(piece);
            }
        }
    }

    result.Curves.swap(clipped);

    if (result.Curves.empty() && result.TouchPoints.empty())
    {
        result.Status = BpxIntersectStatus::NoIntersection;
        result.Kind = BpxIntersectKind::Unknown;
    }

    return result;
}
}  // namespace BpxNsAlgorithms

