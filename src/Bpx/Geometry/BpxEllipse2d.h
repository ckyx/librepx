/**
 * @file    BpxEllipse2d.h
 * @brief   参数平面内的椭圆 / 椭圆弧（pcurve）
 * @ingroup Geometry
 *
 * @details
 *   参数方程
 *   @f[
 *     P(t) = C + (a\cos(\theta_0 \pm t),\ b\sin(\theta_0 \pm t))
 *   @f]
 *   `t` 为弧度，参数 0 位于参考角 `\theta_0` 方向；`clockwise=true` 时随参数增大
 *   角度减小（用于三维椭圆法向与参数平面法向相反时保持参数一致）。
 *
 *   典型来源：圆柱面上的椭圆交线映射到圆柱 (u, v) 域，或斜切平面上的椭圆孔
 *   映射到平面 (u, v) 域。
 */
#ifndef BPX_GEOMETRY_ELLIPSE2D_H_INCLUDED
#define BPX_GEOMETRY_ELLIPSE2D_H_INCLUDED

#include "BpxCurve2d.h"
#include "BpxPoint2d.h"
#include "BpxNs.h"

namespace BpxNsGeometry
{

class BpxEllipse2d final : public BpxCurve2d
{
public:
    /**
     * @brief 构造参数平面椭圆
     * @param center         中心 (u, v)
     * @param majorRadius    沿参考方向的半轴（> 0 且有限）
     * @param minorRadius    垂直方向的半轴（> 0 且有限）
     * @param referenceAngle 参数 0 处的参考角（弧度，有限）
     * @param clockwise      参数增大时角度是否减小
     * @throw std::invalid_argument 半轴或参考角非法
     */
    BpxEllipse2d(const BpxPoint2d& center,
                 double majorRadius,
                 double minorRadius,
                 double referenceAngle = 0.0,
                 bool clockwise = false);

    ~BpxEllipse2d() override;

    BpxPoint2d Value(double parameter) const override;

    BpxHandle<BpxCurve2d> Clone() const override;

    const BpxPoint2d& Center() const noexcept;
    double MajorRadius() const noexcept;
    double MinorRadius() const noexcept;
    double ReferenceAngle() const noexcept;
    bool IsClockwise() const noexcept;

private:
    BpxPoint2d m_Center;
    double m_MajorRadius;
    double m_MinorRadius;
    double m_ReferenceAngle;
    bool m_Clockwise;
};

}  // namespace BpxNsGeometry
#endif // BPX_GEOMETRY_ELLIPSE2D_H_INCLUDED
