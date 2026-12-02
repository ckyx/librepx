/**
 * @file    BpxLFIntersectAlgo.cpp
 * @brief   直线 × 曲面求交实现（平面/圆柱/球面解析，其余数值）
 * @ingroup Algorithms
 */
#include "BpxLFIntersectAlgo.h"

#include "BpxCylinderSurface.h"
#include "BpxMath.h"
#include "BpxPlaneSurface.h"
#include "BpxSphereSurface.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include "BpxNs.h"

namespace BpxNsAlgorithms
{

namespace
{
/// 数值分支在截取区间上的初始采样段数
constexpr int kScanSegments = 256;

/// 二分求根的最多迭代次数（区间长度按 2^-80 收缩，远超 double 精度）
constexpr int kBisectionIterations = 80;

/// 数值分支里「垂距通过校验」的放宽倍数：采样阶段先粗筛，最后按 1 倍容差验
constexpr double kScreeningFactor = 5.0;

/// 单个交点记录（内部形态，便于统一去重）
void AppendHit(BpxLFIntersectResult& result,
               const BpxPoint3d& point,
               double lineParameter,
               double u,
               double v,
               const BpxTolerance& tolerance)
{
    for (const BpxLFIntersectHit& existing : result.Hits)
    {
        if (existing.Point.Distance2(point) <= tolerance.linear * 10.0)
            return;  // 同一点被相邻采样重复命中
    }

    BpxLFIntersectHit hit;
    hit.Point = point;
    hit.LineParameter = lineParameter;
    hit.U = u;
    hit.V = v;

    result.Hits.push_back(hit);
}

/// 把交点参数规整到曲面参数（解析分支用：交点 -> Project）
bool ProjectHit(const BpxSurface3d& surface,
                const BpxPoint3d& point,
                const BpxTolerance& tolerance,
                double& u,
                double& v)
{
    const BpxSurfacePointProjection projection =
        BpxIntersectSupportAlgo::ProjectPoint(surface, point, tolerance);

    if (!projection.Valid)
        return false;

    u = projection.U;
    v = projection.V;
    return true;
}

/// 平面 × 直线
BpxLFIntersectResult IntersectPlane(const BpxLine3d& line,
                                    const BpxPlaneSurface& plane,
                                    const BpxTolerance& tolerance)
{
    BpxLFIntersectResult result;

    const BpxVector3d normal = plane.NormalDirection();
    const BpxVector3d& direction = line.Direction();
    const double denominator = BpxNsMath::Dot(normal, direction);

    const double directionLength = direction.Length();
    const double normalDot = denominator / directionLength;

    if (!(std::abs(normalDot) > tolerance.angular))
    {
        // 平行于平面：再看直线起点到平面的有符号距离
        const BpxVector3d offset =
            BpxNsMath::VectorBetween(plane.Origin(), line.Origin());
        const double signedDistance = BpxNsMath::Dot(normal, offset);

        if (std::abs(signedDistance) <= tolerance.linear)
        {
            result.Status = BpxIntersectStatus::Coincident;
            result.LineOnSurface = true;

            const double u = BpxNsMath::Dot(offset, plane.UDirection());
            const double v = BpxNsMath::Dot(offset, plane.VDirection());

            AppendHit(result, line.Origin(), 0.0, u, v, tolerance);
            return result;
        }

        result.Status = BpxIntersectStatus::Parallel;
        return result;
    }

    const BpxVector3d offset =
        BpxNsMath::VectorBetween(plane.Origin(), line.Origin());
    const double parameter = -BpxNsMath::Dot(normal, offset) / denominator;
    const BpxPoint3d point = line.Value(parameter);

    double u = 0.0;
    double v = 0.0;

    if (!ProjectHit(plane, point, tolerance, u, v))
    {
        result.Status = BpxIntersectStatus::Unsupported;
        return result;
    }

    result.Status = BpxIntersectStatus::Ok;
    AppendHit(result, point, parameter, u, v, tolerance);

    return result;
}

/// 圆柱 × 直线
BpxLFIntersectResult IntersectCylinder(const BpxLine3d& line,
                                       const BpxCylinderSurface& cylinder,
                                       const BpxTolerance& tolerance)
{
    BpxLFIntersectResult result;

    const BpxVector3d axis = cylinder.AxisDirection();
    const BpxVector3d& direction = line.Direction();

    // 把问题拆成「沿轴的分量」与「垂直轴的径向分量」：
    //   m(t) = P(t) - Origin = (m0 - (m0·a)a) + t(D - (D·a)a) + (轴向分量)a
    // 径向模长等于半径即为交点，轴向分量自动给出 v。
    const BpxVector3d toOrigin =
        BpxNsMath::VectorBetween(cylinder.Origin(), line.Origin());

    const BpxVector3d directionAxial = axis * BpxNsMath::Dot(direction, axis);
    const BpxVector3d radialDirection = direction - directionAxial;

    const BpxVector3d originAxial = axis * BpxNsMath::Dot(toOrigin, axis);
    const BpxVector3d radialOrigin = toOrigin - originAxial;

    const double a = BpxNsMath::Dot(radialDirection, radialDirection);
    const double b = 2.0 * BpxNsMath::Dot(radialDirection, radialOrigin);
    const double c = BpxNsMath::Dot(radialOrigin, radialOrigin) -
        cylinder.Radius() * cylinder.Radius();

    const double zeroTolerance = BpxIntersectSupportAlgo::ZeroTolerance(tolerance);

    if (!(a > zeroTolerance))
    {
        // 直线平行于轴：径向距离恒定
        const double radialDistance = std::sqrt(std::max(0.0, c +
            cylinder.Radius() * cylinder.Radius()));

        if (std::abs(radialDistance - cylinder.Radius()) <= tolerance.linear)
        {
            result.Status = BpxIntersectStatus::Coincident;
            result.LineOnSurface = true;

            const double parameter = 0.0;
            const BpxPoint3d point = line.Value(parameter);

            double u = 0.0;
            double v = 0.0;
            ProjectHit(cylinder, point, tolerance, u, v);
            AppendHit(result, point, parameter, u, v, tolerance);
            return result;
        }

        result.Status = BpxIntersectStatus::NoIntersection;
        return result;
    }

    const double discriminant = b * b - 4.0 * a * c;

    if (discriminant < -zeroTolerance)
    {
        result.Status = BpxIntersectStatus::NoIntersection;
        return result;
    }

    const double sqrtDiscriminant = std::sqrt(std::max(0.0, discriminant));
    const double denominator = 2.0 * a;

    const double root[2] = {
        (-b - sqrtDiscriminant) / denominator,
        (-b + sqrtDiscriminant) / denominator};

    const int rootCount = sqrtDiscriminant <= zeroTolerance ? 1 : 2;

    result.Status = BpxIntersectStatus::Ok;

    for (int i = 0; i < rootCount; ++i)
    {
        const BpxPoint3d point = line.Value(root[i]);

        double u = 0.0;
        double v = 0.0;
        ProjectHit(cylinder, point, tolerance, u, v);

        AppendHit(result, point, root[i], u, v, tolerance);
    }

    return result;
}

/// 球面 × 直线
BpxLFIntersectResult IntersectSphere(const BpxLine3d& line,
                                     const BpxSphereSurface& sphere,
                                     const BpxTolerance& tolerance)
{
    BpxLFIntersectResult result;

    const BpxVector3d& direction = line.Direction();
    const BpxVector3d offset =
        BpxNsMath::VectorBetween(sphere.Center(), line.Origin());

    const double a = BpxNsMath::Dot(direction, direction);
    const double b = 2.0 * BpxNsMath::Dot(offset, direction);
    const double c = BpxNsMath::Dot(offset, offset) -
        sphere.Radius() * sphere.Radius();

    if (!(a > 0.0))
    {
        result.Status = BpxIntersectStatus::Degenerate;
        return result;
    }

    const double discriminant = b * b - 4.0 * a * c;
    const double zeroTolerance = BpxIntersectSupportAlgo::ZeroTolerance(tolerance);

    if (discriminant < -zeroTolerance)
    {
        result.Status = BpxIntersectStatus::NoIntersection;
        return result;
    }

    const double sqrtDiscriminant = std::sqrt(std::max(0.0, discriminant));
    const double denominator = 2.0 * a;

    const int rootCount = sqrtDiscriminant <= zeroTolerance ? 1 : 2;

    for (int i = 0; i < rootCount; ++i)
    {
        const double parameter = i == 0
            ? (-b - sqrtDiscriminant) / denominator
            : (-b + sqrtDiscriminant) / denominator;

        const BpxPoint3d point = line.Value(parameter);

        double u = 0.0;
        double v = 0.0;
        ProjectHit(sphere, point, tolerance, u, v);

        AppendHit(result, point, parameter, u, v, tolerance);
    }

    result.Status = BpxIntersectStatus::Ok;
    return result;
}

/**
 * @brief 沿法向的有符号偏差与垂距
 * @details
 *   `gap` 为 0 表示点落在曲面的切平面上，配合 `distance`（真垂距）才能
 *   判定「真的在曲面上」。单用 gap 会把「切平面相交但曲面不交」误判为交点。
 */
bool EvaluateGap(const BpxSurface3d& surface,
                 const BpxPoint3d& point,
                 const BpxTolerance& tolerance,
                 double& gap,
                 double& distance,
                 double& u,
                 double& v)
{
    const BpxSurfacePointProjection projection =
        BpxIntersectSupportAlgo::ProjectPoint(surface, point, tolerance);

    if (!projection.Valid)
        return false;

    const BpxVector3d normal = surface.Normal(projection.U, projection.V);

    if (!BpxNsMath::IsFinite(normal))
        return false;

    const double normalLength = normal.Length();

    if (!(normalLength > BpxNsMath::kMinimumLength))
        return false;

    const BpxVector3d residual =
        BpxNsMath::VectorBetween(projection.Point, point);

    gap = BpxNsMath::Dot(residual, normal) / normalLength;
    distance = projection.Distance;
    u = projection.U;
    v = projection.V;

    return std::isfinite(gap) && std::isfinite(distance);
}

/// 通用数值分支：截区间 -> 采样找变号 -> 二分 -> 垂距校验
/// @param providedPatch 显式域；非空时用它算包围盒（可覆盖名义域之外的部分）
BpxLFIntersectResult IntersectNumeric(const BpxLine3d& line,
                                      const BpxSurface3d& surface,
                                      const BpxTolerance& tolerance,
                                      std::size_t maxHits,
                                      const BpxSurfacePatch* providedPatch = nullptr)
{
    BpxLFIntersectResult result;

    const BpxSurfacePatchBox box = (providedPatch != nullptr && providedPatch->Valid())
        ? BpxIntersectSupportAlgo::PatchBox(*providedPatch)
        : BpxIntersectSupportAlgo::PatchBox(surface);

    if (!box.Valid)
    {
        result.Status = BpxIntersectStatus::Unsupported;
        return result;
    }

    double tMin = 0.0;
    double tMax = 0.0;

    if (!BpxIntersectSupportAlgo::LineBoxInterval(line.Origin(), line.Direction(), box, tMin, tMax))
    {
        result.Status = BpxIntersectStatus::NoIntersection;
        return result;
    }

    if (!std::isfinite(tMin) || !std::isfinite(tMax))
    {
        result.Status = BpxIntersectStatus::Unsupported;
        return result;
    }

    if (tMax <= tMin)
    {
        // 只擦到一个点（直线恰好相切于包围盒角点）：按一个采样点处理
        tMax = tMin;
    }

    const double screeningDistance = tolerance.linear * kScreeningFactor;

    double previousT = 0.0;
    double previousGap = 0.0;
    bool hasPrevious = false;
    bool sawCandidate = false;

    for (int i = 0; i <= kScanSegments; ++i)
    {
        const double parameter = kScanSegments == 0
            ? tMin
            : tMin + (tMax - tMin) *
                (static_cast<double>(i) / static_cast<double>(kScanSegments));

        BpxPoint3d point = line.Value(parameter);

        double gap = 0.0;
        double distance = 0.0;
        double u = 0.0;
        double v = 0.0;

        if (!EvaluateGap(surface, point, tolerance, gap, distance, u, v))
        {
            hasPrevious = false;
            continue;
        }

        if (distance <= tolerance.linear)
        {
            AppendHit(result, point, parameter, u, v, tolerance);
        }
        else if (distance <= screeningDistance)
        {
            sawCandidate = true;
        }

        if (hasPrevious && previousGap != 0.0 && gap != 0.0 &&
            (previousGap > 0.0) != (gap > 0.0) &&
            result.Hits.size() < maxHits)
        {
            // 括号内二分：g(t) 从 + 变 - 或反之
            double low = previousT;
            double high = parameter;
            double lowGap = previousGap;

            for (int iteration = 0; iteration < kBisectionIterations; ++iteration)
            {
                const double middle = 0.5 * (low + high);
                const BpxPoint3d middlePoint = line.Value(middle);

                double middleGap = 0.0;
                double middleDistance = 0.0;
                double middleU = 0.0;
                double middleV = 0.0;

                if (!EvaluateGap(surface, middlePoint, tolerance,
                                 middleGap, middleDistance, middleU, middleV))
                {
                    break;
                }

                if (middleDistance <= tolerance.linear)
                {
                    AppendHit(result, middlePoint, middle, middleU, middleV,
                              tolerance);
                    low = high = middle;
                    break;
                }

                if ((middleGap > 0.0) == (lowGap > 0.0))
                {
                    low = middle;
                    lowGap = middleGap;
                }
                else
                {
                    high = middle;
                }

                if (high - low <=
                    (tMax - tMin) * 1e-15)
                {
                    break;
                }
            }

            // 二分收敛后在中点复核垂距，只有真正落在曲面上才记一条
            const double middle = 0.5 * (low + high);
            const BpxPoint3d middlePoint = line.Value(middle);

            double middleGap = 0.0;
            double middleDistance = 0.0;
            double middleU = 0.0;
            double middleV = 0.0;

            if (EvaluateGap(surface, middlePoint, tolerance,
                            middleGap, middleDistance, middleU, middleV) &&
                middleDistance <= tolerance.linear)
            {
                AppendHit(result, middlePoint, middle, middleU, middleV,
                          tolerance);
            }
        }

        previousT = parameter;
        previousGap = gap;
        hasPrevious = true;

        if (result.Hits.size() >= maxHits)
            break;
    }

    if (!result.Hits.empty())
    {
        if (result.Hits.size() > maxHits)
            result.Hits.resize(maxHits);

        result.Status = BpxIntersectStatus::Ok;
        return result;
    }

    result.Status = sawCandidate
        ? BpxIntersectStatus::NotConverged
        : BpxIntersectStatus::NoIntersection;

    return result;
}
}  // namespace

BpxLFIntersectResult BpxLFIntersectAlgo::Intersect(
    const BpxLine3d& line,
    const BpxSurface3d& surface,
    const BpxTolerance& tolerance,
    std::size_t maxHits)
{
    if (!BpxNsMath::IsFinite(line.Origin()) ||
        !(line.Direction().Length() > BpxNsMath::kMinimumLength))
    {
        BpxLFIntersectResult result;
        result.Status = BpxIntersectStatus::Degenerate;
        return result;
    }

    if (maxHits == 0)
    {
        BpxLFIntersectResult result;
        result.Status = BpxIntersectStatus::OutOfDomain;
        return result;
    }

    if (const BpxPlaneSurface* plane = dynamic_cast<const BpxPlaneSurface*>(&surface))
        return IntersectPlane(line, *plane, tolerance);

    if (const BpxCylinderSurface* cylinder =
            dynamic_cast<const BpxCylinderSurface*>(&surface))
    {
        return IntersectCylinder(line, *cylinder, tolerance);
    }

    if (const BpxSphereSurface* sphere =
            dynamic_cast<const BpxSphereSurface*>(&surface))
    {
        return IntersectSphere(line, *sphere, tolerance);
    }

    return IntersectNumeric(line, surface, tolerance, maxHits);
}

BpxLFIntersectResult BpxLFIntersectAlgo::Intersect(
    const BpxLine3d& line,
    const BpxSurfacePatch& patch,
    const BpxTolerance& tolerance,
    std::size_t maxHits)
{
    BpxLFIntersectResult result;

    if (!patch.Valid())
    {
        result.Status = BpxIntersectStatus::Unsupported;
        return result;
    }

    if (!BpxNsMath::IsFinite(line.Origin()) ||
        !(line.Direction().Length() > BpxNsMath::kMinimumLength))
    {
        result.Status = BpxIntersectStatus::Degenerate;
        return result;
    }

    if (maxHits == 0)
    {
        result.Status = BpxIntersectStatus::OutOfDomain;
        return result;
    }

    const BpxSurface3d& surface = patch.Geometry();

    // 解析分支（平面/圆柱/球面）没有包围盒问题，直接算完按显式域过滤；
    // 数值分支必须把补片的包围盒传下去，否则搜索区间还停在名义域里。
    const bool analytic =
        dynamic_cast<const BpxPlaneSurface*>(&surface) != nullptr ||
        dynamic_cast<const BpxCylinderSurface*>(&surface) != nullptr ||
        dynamic_cast<const BpxSphereSurface*>(&surface) != nullptr;

    result = analytic
        ? Intersect(line, surface, tolerance, maxHits)
        : IntersectNumeric(line, surface, tolerance, maxHits, &patch);

    // 按显式域过滤：解析分支算的是整张曲面上的解，这里只留窗口内的
    std::vector<BpxLFIntersectHit> kept;

    for (const BpxLFIntersectHit& hit : result.Hits)
    {
        if (BpxIntersectSupportAlgo::PatchContains(patch, hit.U, hit.V))
            kept.push_back(hit);
    }

    result.Hits.swap(kept);

    if (result.Hits.empty())
        result.Status = BpxIntersectStatus::NoIntersection;

    return result;
}
}  // namespace BpxNsAlgorithms

