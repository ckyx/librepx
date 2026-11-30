/**
 * @file    BpxGeometryMath.h
 * @brief   几何模块内部共用的标量/向量小工具
 * @ingroup Geometry
 *
 * @details
 *   BpxPoint3d / BpxVector3d 只保留最基础的值语义运算；曲面求值需要的点积、
 *   向量加法、绕轴旋转与 Bernstein 基函数集中在这里，避免在每个曲面 .cpp 里
 *   重复实现。本头文件只提供 inline 函数，不引入新的库目标。
 *
 *   约定：参与旋转的轴向量必须已单位化；零长度轴的检查由曲面构造期完成。
 */
#ifndef BPX_GEOMETRY_MATH_H_INCLUDED
#define BPX_GEOMETRY_MATH_H_INCLUDED

#include "BpxPoint3d.h"
#include "BpxVector3d.h"

#include <cmath>
#include <cstddef>

namespace BpxGeometryMath
{
/// 判定轴/方向是否退化为零向量时使用的长度阈值
constexpr double kMinimumLength = 1e-12;

inline bool IsFinite(double value) noexcept
{
    return std::isfinite(value);
}

inline bool IsFinite(const BpxPoint3d& point) noexcept
{
    return std::isfinite(point.X())
        && std::isfinite(point.Y())
        && std::isfinite(point.Z());
}

inline bool IsFinite(const BpxVector3d& vector) noexcept
{
    return std::isfinite(vector.X())
        && std::isfinite(vector.Y())
        && std::isfinite(vector.Z());
}

/// 点积
inline double Dot(const BpxVector3d& a, const BpxVector3d& b) noexcept
{
    return a.X() * b.X() + a.Y() * b.Y() + a.Z() * b.Z();
}

/// 向量加法（BpxVector3d 只提供减法）
inline BpxVector3d Add(const BpxVector3d& a, const BpxVector3d& b) noexcept
{
    return BpxVector3d(
        a.X() + b.X(),
        a.Y() + b.Y(),
        a.Z() + b.Z());
}

/// to - from，作为向量
inline BpxVector3d VectorBetween(
    const BpxPoint3d& from,
    const BpxPoint3d& to) noexcept
{
    return BpxVector3d(
        to.X() - from.X(),
        to.Y() - from.Y(),
        to.Z() - from.Z());
}

/// 把参数夹到闭区间 [low, high]
inline double Clamp(double value, double low, double high) noexcept
{
    return value < low ? low : (value > high ? high : value);
}

/**
 * @brief 绕单位轴旋转向量（Rodrigues 公式）
 * @param vector 待旋转向量
 * @param unitAxis 旋转轴，必须单位化且非零
 * @param angle 旋转角（弧度，右手定则）
 */
inline BpxVector3d RotateVector(
    const BpxVector3d& vector,
    const BpxVector3d& unitAxis,
    double angle) noexcept
{
    const double cosine = std::cos(angle);
    const double sine = std::sin(angle);

    // v·cosθ + (k × v)·sinθ + k·(k·v)·(1-cosθ)
    return Add(
        Add(vector * cosine, unitAxis.Cross(vector) * sine),
        unitAxis * (Dot(unitAxis, vector) * (1.0 - cosine)));
}

/**
 * @brief 绕经过 axisOrigin、方向为 unitAxis 的轴旋转点
 * @param point 待旋转点
 * @param axisOrigin 轴上一点
 * @param unitAxis 单位旋转轴
 * @param angle 旋转角（弧度）
 */
inline BpxPoint3d RotatePoint(
    const BpxPoint3d& point,
    const BpxPoint3d& axisOrigin,
    const BpxVector3d& unitAxis,
    double angle) noexcept
{
    const BpxVector3d relative = VectorBetween(axisOrigin, point);
    return axisOrigin + RotateVector(relative, unitAxis, angle);
}

/**
 * @brief 取一个与单位轴垂直的单位向量
 * @param unitAxis 单位轴
 * @note 通过参考向量叉乘构造；参考向量按轴的主分量选取，避免近零叉积。
 */
inline BpxVector3d AnyPerpendicularUnit(const BpxVector3d& unitAxis) noexcept
{
    const BpxVector3d reference =
        (std::abs(unitAxis.X()) < 0.9)
            ? BpxVector3d(1.0, 0.0, 0.0)
            : BpxVector3d(0.0, 1.0, 0.0);

    return reference.Cross(unitAxis).Normalized();
}

/// 二项式系数 C(n, k)，以 double 返回
inline double Binomial(std::size_t n, std::size_t k) noexcept
{
    if (k > n)
    {
        return 0.0;
    }

    if (k > n - k)
    {
        k = n - k;
    }

    double result = 1.0;

    for (std::size_t i = 1; i <= k; ++i)
    {
        result *= static_cast<double>(n - k + i) /
                  static_cast<double>(i);
    }

    return result;
}

/// Bernstein 基函数 B_{i,degree}(t)
inline double Bernstein(
    std::size_t i,
    std::size_t degree,
    double t) noexcept
{
    if (i > degree)
    {
        return 0.0;
    }

    const double ti = std::pow(t, static_cast<double>(i));
    const double si =
        std::pow(1.0 - t, static_cast<double>(degree - i));

    return Binomial(degree, i) * ti * si;
}

/**
 * @brief Bernstein 基函数的解析导数
 * @details B'_{i,n}(t) = n * (B_{i-1,n-1}(t) - B_{i,n-1}(t))，
 *          下标越界的基函数按 0 处理。
 */
inline double BernsteinDerivative(
    std::size_t i,
    std::size_t degree,
    double t) noexcept
{
    if (degree == 0)
    {
        return 0.0;
    }

    const double previous =
        (i == 0) ? 0.0 : Bernstein(i - 1, degree - 1, t);
    const double current =
        (i == degree) ? 0.0 : Bernstein(i, degree - 1, t);

    return static_cast<double>(degree) * (previous - current);
}

}  // namespace BpxGeometryMath

#endif  // BPX_GEOMETRY_MATH_H_INCLUDED
