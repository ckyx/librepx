#ifndef BPX_GEOMETRY_ROTATEDCURVE3D_H_INCLUDED
#define BPX_GEOMETRY_ROTATEDCURVE3D_H_INCLUDED

#include "BpxCurve3d.h"
#include "BpxPoint3d.h"
#include "BpxVector3d.h"
#include "BpxNs.h"

namespace BpxNsGeometry
{

/**
 * @brief 旋转曲线：C'(t) = Rot(axis, angle) · (C(t) - axisOrigin) + axisOrigin
 * @ingroup Geometry
 *
 * @details
 *   与 `BpxTranslatedCurve3d` 对称：保留基曲线的参数化与形状，只把空间位置
 *   整体绕轴旋转。用于旋转体的端面边（起始/终止位置的轮廓副本）。
 *   构造期克隆基曲线，调用方之后可销毁原曲线。
 */
class BpxRotatedCurve3d final : public BpxCurve3d
{
public:
    /**
     * @brief 构造旋转曲线
     * @param basis  基曲线（构造期 Clone）
     * @param axisOrigin 轴上一点
     * @param axisDirection 轴方向（不必单位化，构造期会单位化）
     * @param angle 旋转角（弧度，右手定则）
     * @throw std::invalid_argument 基曲线克隆失败、轴为零/非有限、轴原点非有限，或角度非有限
     */
    BpxRotatedCurve3d(
        const BpxCurve3d& basis,
        const BpxPoint3d& axisOrigin,
        const BpxVector3d& axisDirection,
        double angle);

    ~BpxRotatedCurve3d() override = default;

    BpxPoint3d Value(double parameter) const override;

    BpxHandle<BpxCurve3d> Clone() const override;

    /** @return 构造期克隆的基曲线 */
    const BpxCurve3d& Basis() const noexcept;

    /// 轴上一点
    const BpxPoint3d& AxisOrigin() const noexcept;

    /// 单位轴
    const BpxVector3d& AxisDirection() const noexcept;

    /// 旋转角（弧度）
    double Angle() const noexcept;

private:
    BpxHandle<BpxCurve3d> m_Basis;
    BpxPoint3d m_AxisOrigin;
    BpxVector3d m_AxisDirection;
    double m_Angle = 0.0;
};

}  // namespace BpxNsGeometry
#endif  // BPX_GEOMETRY_ROTATEDCURVE3D_H_INCLUDED
