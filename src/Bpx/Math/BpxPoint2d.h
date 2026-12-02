/**
 * @file  BpxPoint2d.h
 * @brief 二维参数点（曲面 u/v 平面内的值类型）
 * @ingroup Math
 *
 * @details
 *   只承载 (u, v) 两个参数坐标，不表示三维空间位置。用于 pcurve、参数域边界
 *   和后续参数域三角化。纯值类型，构造后不可变。
 */
#ifndef BPX_MATH_POINT2D_H_INCLUDED
#define BPX_MATH_POINT2D_H_INCLUDED
#include "BpxNs.h"

namespace BpxNsMath
{

class BpxPoint2d
{
public:
    BpxPoint2d(double u, double v);

    /** @return u 分量 */
    double U() const noexcept;

    /** @return v 分量 */
    double V() const noexcept;

    /**
     * @brief 计算到另一点的欧氏距离
     * @note  命名沿用现有 `Distance2` 习惯，返回实际距离，不是平方距离。
     */
    double Distance2(const BpxPoint2d& other) const;

private:
    double m_U;
    double m_V;
};

}  // namespace BpxNsMath
#endif // BPX_MATH_POINT2D_H_INCLUDED
