/**
 * @file    BpxCircle3d.h
 * @brief   三维圆 / 圆弧（解析参数曲线）
 * @ingroup Geometry
 *
 * @details
 *   圆由「圆心 + 法向 + 参考方向 + 半径」定义。记单位法向为 N、参考方向为 U，
 *   并令 V = N × U，则参数方程为
 *   @f[
 *     C(t) = O + R\,(\cos t \cdot U + \sin t \cdot V)
 *   @f]
 *   t 为弧度，逆着法向 N 观察时为逆时针方向。
 *
 *   该曲线用于承载 STEP 的 `CIRCLE` 实体；`CIRCLE` 的
 *   `AXIS2_PLACEMENT_3D` 正好给出圆心、法向与参考方向。
 *
 * @par 参数域
 *   圆是周期曲线，参数以 `2π` 为周期；裸 `BpxCircle3d` 不裁剪参数，
 *   由 `BpxTpEdge` 的 `[FirstParameter, LastParameter]` 表达圆弧区间。
 *
 * @par 线程安全
 *   构造后不可变，`Value()` / `Project()` / `Clone()` 可并发调用。
 */
#ifndef BPX_GEOMETRY_CIRCLE3D_H_INCLUDED
#define BPX_GEOMETRY_CIRCLE3D_H_INCLUDED

#include "BpxCurve3d.h"
#include "BpxPoint3d.h"
#include "BpxVector3d.h"
#include "BpxNs.h"

namespace BpxNsGeometry
{

class BpxCircle3d final : public BpxCurve3d
{
public:
    /**
     * @brief 构造圆
     * @param center       圆心
     * @param normal       圆所在平面的法向（非零，内部单位化）
     * @param refDirection 参数 0 处的径向方向（非零且不与法向平行）
     * @param radius       半径（> 0）
     * @throw std::invalid_argument 方向为零/平行，或半径非正/非有限
     */
    BpxCircle3d(const BpxPoint3d& center,
                const BpxVector3d& normal,
                const BpxVector3d& refDirection,
                double radius);

    ~BpxCircle3d() override;

    BpxPoint3d Value(double parameter) const override;

    BpxHandle<BpxCurve3d> Clone() const override;

    const BpxPoint3d& Center() const noexcept;
    const BpxVector3d& NormalDirection() const noexcept;
    const BpxVector3d& UDirection() const noexcept;
    const BpxVector3d& VDirection() const noexcept;
    double Radius() const noexcept;

    /** @return 参数 0..2π 内的角度（弧度） */
    double Project(const BpxPoint3d& point) const;

private:
    BpxPoint3d m_Center;
    BpxVector3d m_Normal;
    BpxVector3d m_UDirection;
    BpxVector3d m_VDirection;
    double m_Radius = 0.0;
};

}  // namespace BpxNsGeometry
#endif // BPX_GEOMETRY_CIRCLE3D_H_INCLUDED
