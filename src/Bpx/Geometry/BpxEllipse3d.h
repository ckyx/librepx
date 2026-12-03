/**
 * @file    BpxEllipse3d.h
 * @brief   三维椭圆 / 椭圆弧（解析参数曲线）
 * @ingroup Geometry
 *
 * @details
 *   椭圆由「中心 + 法向 + 长轴方向 + 两半轴」定义。记单位法向为 N、长轴方向为 U，
 *   令 V = N × U，参数方程为
 *   @f[
 *     E(t) = O + a\cos t \cdot U + b\sin t \cdot V
 *   @f]
 *   `a` 是沿 U 的半轴（MajorRadius），`b` 是沿 V 的半轴（MinorRadius），
 *   t 为弧度，逆着 N 观察时为逆时针方向。
 *
 *   典型来源：平面与圆柱斜交。设圆柱半径 r、轴线与平面法向夹角 θ，则交线是椭圆，
 *   半轴为 @f$ r / \cos\theta @f$ 与 @f$ r @f$，长轴沿平面的最陡方向。
 *
 * @par 参数域
 *   椭圆是周期曲线，参数以 `2π` 为周期；裸曲线不裁剪参数，由 `BpxTpEdge` 的
 *   `[FirstParameter, LastParameter]` 表达椭圆弧区间。
 *
 * @par 线程安全
 *   构造后不可变，`Value()` / `Project()` / `Clone()` 可并发调用。
 */
#ifndef BPX_GEOMETRY_ELLIPSE3D_H_INCLUDED
#define BPX_GEOMETRY_ELLIPSE3D_H_INCLUDED

#include "BpxCurve3d.h"
#include "BpxPoint3d.h"
#include "BpxVector3d.h"
#include "BpxNs.h"

namespace BpxNsGeometry
{

class BpxEllipse3d final : public BpxCurve3d
{
public:
    /**
     * @brief 构造椭圆
     * @param center         中心
     * @param normal         椭圆所在平面的法向（非零，内部单位化）
     * @param majorDirection 参数 0 处的半轴方向（非零且不与法向平行，内部正交化）
     * @param majorRadius    沿 majorDirection 的半轴（> 0）
     * @param minorRadius    垂直于 majorDirection 的半轴（> 0，通常小于等于 majorRadius）
     * @throw std::invalid_argument 方向为零/平行，或半轴非正/非有限
     */
    BpxEllipse3d(const BpxPoint3d& center,
                 const BpxVector3d& normal,
                 const BpxVector3d& majorDirection,
                 double majorRadius,
                 double minorRadius);

    ~BpxEllipse3d() override;

    BpxPoint3d Value(double parameter) const override;

    BpxHandle<BpxCurve3d> Clone() const override;

    const BpxPoint3d& Center() const noexcept;
    const BpxVector3d& NormalDirection() const noexcept;
    const BpxVector3d& MajorDirection() const noexcept;
    const BpxVector3d& MinorDirection() const noexcept;
    double MajorRadius() const noexcept;
    double MinorRadius() const noexcept;
    double Eccentricity() const noexcept;

    /** @return 参数 0..2π 内的角度（弧度） */
    double Project(const BpxPoint3d& point) const;

private:
    BpxPoint3d m_Center;
    BpxVector3d m_Normal;
    BpxVector3d m_MajorDirection;
    BpxVector3d m_MinorDirection;
    double m_MajorRadius = 0.0;
    double m_MinorRadius = 0.0;
};

}  // namespace BpxNsGeometry
#endif // BPX_GEOMETRY_ELLIPSE3D_H_INCLUDED
