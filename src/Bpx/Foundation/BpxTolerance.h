#ifndef BPX_FOUNDATION_TOLERANCE_H_INCLUDED
#define BPX_FOUNDATION_TOLERANCE_H_INCLUDED

#include <cmath>
#include <limits>
#include "BpxNs.h"

namespace BpxNsFoundation
{

/// 默认线性容差（mm）。工业数据通常按模型尺度选择，这里只是缺省值。
inline constexpr double BpxDefaultLinearTolerance = 1e-6;

/// 默认角度容差（弧度）。
inline constexpr double BpxDefaultAngularTolerance = 1e-9;

/// 线性/角度容差对，后续由每个实体携带并向下传播。
struct BpxTolerance
{
    double linear = BpxDefaultLinearTolerance;
    double angular = BpxDefaultAngularTolerance;

    bool IsValid() const noexcept
    {
        return std::isfinite(linear) && linear > 0.0
            && std::isfinite(angular) && angular > 0.0;
    }
};

inline constexpr BpxTolerance BpxDefaultTolerance() noexcept
{
    return BpxTolerance{};
}

/// 标量近似相等；NaN 恒为 false，同号无穷只在完全相等时为 true。
inline bool BpxNearlyEqual(
    double a,
    double b,
    double tolerance = BpxDefaultLinearTolerance) noexcept
{
    if (std::isnan(a) || std::isnan(b))
    {
        return false;
    }
    if (a == b)
    {
        return true;
    }
    if (!std::isfinite(a) || !std::isfinite(b))
    {
        return false;
    }
    return std::abs(a - b) <= tolerance;
}

inline bool BpxNearlyZero(
    double value,
    double tolerance = BpxDefaultLinearTolerance) noexcept
{
    return std::isfinite(value) && std::abs(value) <= tolerance;
}

inline bool BpxNearlyLess(
    double a,
    double b,
    double tolerance = BpxDefaultLinearTolerance) noexcept
{
    return a < b - tolerance;
}

inline bool BpxNearlyGreater(
    double a,
    double b,
    double tolerance = BpxDefaultLinearTolerance) noexcept
{
    return a > b + tolerance;
}

}  // namespace BpxNsFoundation
#endif
