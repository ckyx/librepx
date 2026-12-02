/**
 * @file    BpxIntersectSupportAlgo.cpp
 * @brief   求交支撑工具的实现：包围盒采样、投影精化、slab 区间
 * @ingroup Algorithms
 */
#include "BpxIntersectSupportAlgo.h"

#include "BpxMath.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include "BpxNs.h"

namespace BpxNsAlgorithms
{

namespace
{
/// 参数方向的下限采样段数：太少会把弯的补片估成一条线
constexpr int kMinimumSamplesPerDirection = 4;

/// 中心差分步长：相对当前参数值的下限，避免 u≈0 时步长塌成 0
constexpr double kDerivativeStepFloor = 1e-7;

/// Gauss–Newton 一步的最大参数位移（防止初值很差时一步飞出参数域）
constexpr double kMaximumParameterStep = 1.0;

bool IsUsableDomain(double uMin, double uMax, double vMin, double vMax)
{
    return std::isfinite(uMin) && std::isfinite(uMax)
        && std::isfinite(vMin) && std::isfinite(vMax)
        && uMax > uMin && vMax > vMin;
}

/// 参数空间中心差分：返回 dS/du 与 dS/dv
bool EvaluateDerivatives(const BpxSurface3d& surface,
                         double u,
                         double v,
                         const BpxPoint3d& value,
                         BpxVector3d& du,
                         BpxVector3d& dv)
{
    const double stepU = std::max(kDerivativeStepFloor, std::abs(u) * 1e-6);
    const double stepV = std::max(kDerivativeStepFloor, std::abs(v) * 1e-6);

    const BpxPoint3d plusU = surface.Value(u + stepU, v);
    const BpxPoint3d minusU = surface.Value(u - stepU, v);
    const BpxPoint3d plusV = surface.Value(u, v + stepV);
    const BpxPoint3d minusV = surface.Value(u, v - stepV);

    if (!BpxNsMath::IsFinite(plusU) || !BpxNsMath::IsFinite(minusU) ||
        !BpxNsMath::IsFinite(plusV) || !BpxNsMath::IsFinite(minusV))
    {
        return false;
    }

    du = BpxNsMath::VectorBetween(minusU, plusU) * (1.0 / (2.0 * stepU));
    dv = BpxNsMath::VectorBetween(minusV, plusV) * (1.0 / (2.0 * stepV));

    (void)value;
    return BpxNsMath::IsFinite(du) && BpxNsMath::IsFinite(dv);
}

/// 单个轴向的 slab 约束；返回 false 表示该轴直接判空
bool ApplyAxisSlab(double origin,
                   double direction,
                   double boxMin,
                   double boxMax,
                   double& tMin,
                   double& tMax)
{
    if (direction == 0.0)
        return origin >= boxMin && origin <= boxMax;

    double lower = (boxMin - origin) / direction;
    double upper = (boxMax - origin) / direction;

    if (lower > upper)
        std::swap(lower, upper);

    tMin = std::max(tMin, lower);
    tMax = std::min(tMax, upper);

    return tMin <= tMax;
}
/// 在显式参数矩形上采样出包围盒（两个公开入口共用这一份实现）
BpxSurfacePatchBox SampleBox(const BpxSurface3d& surface,
                             double uMin,
                             double uMax,
                             double vMin,
                             double vMax,
                             int samplesPerDirection)
{
    BpxSurfacePatchBox box;

    if (!IsUsableDomain(uMin, uMax, vMin, vMax))
        return box;

    const int steps = std::max(kMinimumSamplesPerDirection, samplesPerDirection);

    double minX = std::numeric_limits<double>::infinity();
    double minY = minX;
    double minZ = minX;
    double maxX = -minX;
    double maxY = -minX;
    double maxZ = -minX;

    bool found = false;

    for (int i = 0; i <= steps; ++i)
    {
        const double u = uMin + (uMax - uMin) *
            (static_cast<double>(i) / static_cast<double>(steps));

        for (int j = 0; j <= steps; ++j)
        {
            const double v = vMin + (vMax - vMin) *
                (static_cast<double>(j) / static_cast<double>(steps));

            const BpxPoint3d point = surface.Value(u, v);

            if (!BpxNsMath::IsFinite(point))
                continue;

            minX = std::min(minX, point.X());
            minY = std::min(minY, point.Y());
            minZ = std::min(minZ, point.Z());
            maxX = std::max(maxX, point.X());
            maxY = std::max(maxY, point.Y());
            maxZ = std::max(maxZ, point.Z());
            found = true;
        }
    }

    if (!found)
        return box;

    // 采样包围盒会「缩水」：采样网格很少正好落在极值点上（圆环的 ±(R+r)
    // 就落在两个采样之间，实测只有 5.909 而不是 6）。数值求交若按这个盒截
    // 区间，正好压在边界上的交点会被裁掉，所以按对角线 2% 外扩一圈。
    const double rawDiagonal = std::sqrt((maxX - minX) * (maxX - minX) +
                                         (maxY - minY) * (maxY - minY) +
                                         (maxZ - minZ) * (maxZ - minZ));

    const double margin = rawDiagonal > 0.0 ? rawDiagonal * 0.02 : 0.0;

    box.Min = BpxPoint3d(minX - margin, minY - margin, minZ - margin);
    box.Max = BpxPoint3d(maxX + margin, maxY + margin, maxZ + margin);
    box.Valid = true;

    return box;
}

/**
 * @brief 从给定参数初值做 Gauss–Newton 精化（两个公开投影入口共用）
 * @details
 *   `u`、`v` 是**热启动**初值：沿着交线逐步前进时，上一步的 (u,v) 就是当前
 *   步极好的初值，比让曲面自己反算更稳（周期曲面上反算容易跳到相邻周期）。
 *   循环里维护「目前最好的解」，所以即使迭代没收敛到容差内，返回的也是路径
 *   上垂距最小的那一组参数，而不是最后一次发散的结果。
 */
BpxSurfacePointProjection RefineFrom(const BpxSurface3d& surface,
                                     const BpxPoint3d& point,
                                     double u,
                                     double v,
                                     const BpxTolerance& tolerance,
                                     int maxIterations)
{
    BpxSurfacePointProjection result;

    double bestU = u;
    double bestV = v;
    BpxPoint3d bestPoint = surface.Value(u, v);
    double bestDistance = std::numeric_limits<double>::infinity();

    if (BpxNsMath::IsFinite(bestPoint))
        bestDistance = bestPoint.Distance2(point);

    const int iterations = std::max(1, maxIterations);

    for (int i = 0; i < iterations; ++i)
    {
        const BpxPoint3d value = surface.Value(u, v);

        if (!BpxNsMath::IsFinite(value))
            break;

        const BpxVector3d residual = BpxNsMath::VectorBetween(value, point);
        const double distance = residual.Length();

        if (distance < bestDistance)
        {
            bestDistance = distance;
            bestU = u;
            bestV = v;
            bestPoint = value;
        }

        if (distance <= tolerance.linear)
            break;

        BpxVector3d derivativeU;
        BpxVector3d derivativeV;

        if (!EvaluateDerivatives(surface, u, v, value, derivativeU, derivativeV))
            break;

        // Gauss–Newton：最小化 |S(u,v) - P|²，正规方程 (JᵀJ)δ = Jᵀr
        const double a = BpxNsMath::Dot(derivativeU, derivativeU);
        const double b = BpxNsMath::Dot(derivativeU, derivativeV);
        const double c = BpxNsMath::Dot(derivativeV, derivativeV);
        const double d = BpxNsMath::Dot(derivativeU, residual);
        const double e = BpxNsMath::Dot(derivativeV, residual);

        const double determinant = a * c - b * b;

        if (!std::isfinite(determinant) ||
            std::abs(determinant) <= 1e-18)
        {
            break;  // 切向/退化：法向方程奇异，保持当前最好解
        }

        double stepU = (c * d - b * e) / determinant;
        double stepV = (a * e - b * d) / determinant;

        if (!std::isfinite(stepU) || !std::isfinite(stepV))
            break;

        stepU = BpxNsMath::Clamp(stepU, -kMaximumParameterStep, kMaximumParameterStep);
        stepV = BpxNsMath::Clamp(stepV, -kMaximumParameterStep, kMaximumParameterStep);

        u += stepU;
        v += stepV;

        if (std::abs(stepU) + std::abs(stepV) <= 1e-15)
            break;
    }

    result.U = bestU;
    result.V = bestV;
    result.Point = bestPoint;
    result.Distance = bestDistance;
    result.Valid = std::isfinite(bestDistance);

    return result;
}
}  // namespace

BpxSurfacePatchBox BpxIntersectSupportAlgo::PatchBox(const BpxSurface3d& surface,
                                          int samplesPerDirection)
{
    double uMin = 0.0;
    double uMax = 0.0;
    double vMin = 0.0;
    double vMax = 0.0;

    surface.ParameterDomain(uMin, uMax, vMin, vMax);

    return SampleBox(surface, uMin, uMax, vMin, vMax, samplesPerDirection);
}

BpxSurfacePatch BpxIntersectSupportAlgo::PatchFromDomain(
    const BpxHandle<BpxSurface3d>& surface,
    double uPadding,
    double vPadding)
{
    BpxSurfacePatch patch;

    if (surface.IsNull())
        return patch;

    double uMin = 0.0;
    double uMax = 0.0;
    double vMin = 0.0;
    double vMax = 0.0;

    surface->ParameterDomain(uMin, uMax, vMin, vMax);

    if (!IsUsableDomain(uMin, uMax, vMin, vMax))
        return patch;

    const double uWidth = uMax - uMin;
    const double vWidth = vMax - vMin;

    const double uPad = std::isfinite(uPadding) && uPadding > 0.0
        ? uWidth * uPadding : 0.0;
    const double vPad = std::isfinite(vPadding) && vPadding > 0.0
        ? vWidth * vPadding : 0.0;

    patch.Surface = surface;
    patch.UMin = uMin - uPad;
    patch.UMax = uMax + uPad;
    patch.VMin = vMin - vPad;
    patch.VMax = vMax + vPad;
    patch.PeriodicU = surface->IsPeriodicU();
    patch.PeriodicV = surface->IsPeriodicV();

    return patch;
}

BpxSurfacePatchBox BpxIntersectSupportAlgo::PatchBox(const BpxSurfacePatch& patch,
                                          int samplesPerDirection)
{
    if (!patch.Valid())
        return BpxSurfacePatchBox{};

    return SampleBox(patch.Geometry(),
                     patch.UMin, patch.UMax, patch.VMin, patch.VMax,
                     samplesPerDirection);
}

bool BpxIntersectSupportAlgo::PatchContains(const BpxSurfacePatch& patch,
                                 double u,
                                 double v)
{
    if (!patch.Valid() || !std::isfinite(u) || !std::isfinite(v))
        return false;

    const double uWidth = patch.UWidth();
    const double vWidth = patch.VWidth();

    // 周期方向：把参数平移到窗口附近（窗口宽度就是周期宽度）
    if (patch.PeriodicU && uWidth > 0.0)
    {
        while (u < patch.UMin)
            u += uWidth;
        while (u > patch.UMax)
            u -= uWidth;
    }

    if (patch.PeriodicV && vWidth > 0.0)
    {
        while (v < patch.VMin)
            v += vWidth;
        while (v > patch.VMax)
            v -= vWidth;
    }

    return u >= patch.UMin && u <= patch.UMax &&
           v >= patch.VMin && v <= patch.VMax;
}

BpxSurfacePointProjection BpxIntersectSupportAlgo::ProjectPoint(
    const BpxSurface3d& surface,
    const BpxPoint3d& point,
    const BpxTolerance& tolerance,
    int maxIterations)
{
    BpxSurfacePointProjection result;

    if (!BpxNsMath::IsFinite(point))
        return result;

    double u = 0.0;
    double v = 0.0;

    if (!surface.Project(point, u, v) ||
        !std::isfinite(u) || !std::isfinite(v))
    {
        return result;
    }

    return RefineFrom(surface, point, u, v, tolerance, maxIterations);
}

BpxSurfacePointProjection BpxIntersectSupportAlgo::ProjectPoint(
    const BpxSurface3d& surface,
    const BpxPoint3d& point,
    double initialU,
    double initialV,
    const BpxTolerance& tolerance,
    int maxIterations)
{
    if (!BpxNsMath::IsFinite(point))
        return BpxSurfacePointProjection();

    // 热启动初值非法就退回「曲面自己反算」：热启动是加速与稳定，不是必需路径
    if (!std::isfinite(initialU) || !std::isfinite(initialV))
        return BpxIntersectSupportAlgo::ProjectPoint(surface, point, tolerance, maxIterations);

    return RefineFrom(surface, point, initialU, initialV, tolerance, maxIterations);
}

bool BpxIntersectSupportAlgo::LineBoxInterval(const BpxPoint3d& origin,
                            const BpxVector3d& direction,
                            const BpxSurfacePatchBox& box,
                            double& tMin,
                            double& tMax)
{
    tMin = -std::numeric_limits<double>::infinity();
    tMax = std::numeric_limits<double>::infinity();

    if (!box.Valid || !BpxNsMath::IsFinite(origin) || !BpxNsMath::IsFinite(direction))
        return false;

    if (!(direction.Length() > BpxNsMath::kMinimumLength))
        return false;

    if (!ApplyAxisSlab(origin.X(), direction.X(),
                       box.Min.X(), box.Max.X(), tMin, tMax))
        return false;

    if (!ApplyAxisSlab(origin.Y(), direction.Y(),
                       box.Min.Y(), box.Max.Y(), tMin, tMax))
        return false;

    if (!ApplyAxisSlab(origin.Z(), direction.Z(),
                       box.Min.Z(), box.Max.Z(), tMin, tMax))
        return false;

    return tMin <= tMax;
}
}  // namespace BpxNsAlgorithms

