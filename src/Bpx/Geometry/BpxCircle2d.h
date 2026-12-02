/**
 * @file  BpxCircle2d.h
 * @brief 参数平面内的圆 / 圆弧（pcurve）
 * @ingroup Geometry
 *
 * @details
 *   @f$ P(t) = C + R(\cos(\theta_0 \pm t), \sin(\theta_0 \pm t)) @f$
 *   `t` 为弧度，参数 0 位于参考角 `\theta_0` 方向；`clockwise=true` 时随参数增大
 *   角度减小（用于三维圆法向与参数平面法向相反时保持参数一致性）。
 */
#ifndef BPX_GEOMETRY_CIRCLE2D_H_INCLUDED
#define BPX_GEOMETRY_CIRCLE2D_H_INCLUDED

#include "BpxCurve2d.h"
#include "BpxPoint2d.h"
#include "BpxNs.h"

namespace BpxNsGeometry
{

class BpxCircle2d final : public BpxCurve2d
{
public:
    /**
     * @brief 构造参数平面圆
     * @param center         圆心 (u, v)
     * @param radius         半径（> 0 且有限）
     * @param referenceAngle 参数 0 处的参考角（弧度，有限）
     * @param clockwise      参数增大时角度是否减小
     * @throw std::invalid_argument 半径或参考角非法
     */
    BpxCircle2d(const BpxPoint2d& center,
                double radius,
                double referenceAngle = 0.0,
                bool clockwise = false);

    ~BpxCircle2d() override;

    BpxPoint2d Value(double parameter) const override;

    BpxHandle<BpxCurve2d> Clone() const override;

    const BpxPoint2d& Center() const noexcept;
    double Radius() const noexcept;
    double ReferenceAngle() const noexcept;
    bool IsClockwise() const noexcept;

private:
    BpxPoint2d m_Center;
    double m_Radius;
    double m_ReferenceAngle;
    bool m_Clockwise;
};

}  // namespace BpxNsGeometry
#endif // BPX_GEOMETRY_CIRCLE2D_H_INCLUDED
