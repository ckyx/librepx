#ifndef BPX_GEOMETRY_LINEARSWEEPSURFACE_H_INCLUDED
#define BPX_GEOMETRY_LINEARSWEEPSURFACE_H_INCLUDED

#include "BpxCurve3d.h"
#include "BpxSurface3d.h"
#include "BpxVector3d.h"
#include "BpxNs.h"

namespace BpxNsGeometry
{

/**
 * @brief 线性拉伸曲面：把一条曲线沿固定向量扫掠
 * @ingroup Geometry
 *
 * @details
 *   设 profile 为 C(u)，扫掠向量为 d，则
 *   @f[ S(u,v) = C(u) + v\,d,\qquad v\in[0,1] @f]
 *   `u` 使用 profile 自身的参数；`v=0` 是底边，`v=1` 是顶边。构造期克隆
 *   profile，之后原曲线可销毁。
 *
 *   该曲面是 BpxMakeExtrusion 侧面片的精确几何载体，支持直线、圆、Bézier、NURBS
 *   等任意 BpxCurve3d 派生曲线。
 */
class BpxLinearSweepSurface final : public BpxSurface3d
{
public:
    /**
     * @brief 构造线性拉伸曲面
     * @param profile        母线曲线（构造期 Clone）
     * @param sweepVector    从底边指向顶边的完整位移（非零、有限）
     * @param firstParameter 曲面 u 下界（有限）
     * @param lastParameter  曲面 u 上界（有限且大于 firstParameter）
     * @throw std::invalid_argument 参数非法或 profile 克隆失败
     */
    BpxLinearSweepSurface(
        const BpxCurve3d& profile,
        const BpxVector3d& sweepVector,
        double firstParameter,
        double lastParameter);

    ~BpxLinearSweepSurface() override = default;

    BpxPoint3d Value(double u, double v) const override;

    /**
     * @brief 求单位法向
     * @details 对 profile 做中心差分得到 ∂S/∂u，再与 sweepVector 叉积；
     *          退化点返回零向量。
     */
    BpxVector3d Normal(double u, double v) const override;

    BpxHandle<BpxSurface3d> Clone() const override;

    /** @brief 名义参数域：`[first,last] × [0,1]` */
    void ParameterDomain(
        double& uMin,
        double& uMax,
        double& vMin,
        double& vMax) const override;

    /**
     * @brief u 方向是否周期
     * @details 源 profile 在 [first,last] 两端回到同一点时（完整圆、闭合
     *          B 样条等），拉伸侧面是闭合柱面，u 方向按参数域宽度周期。
     *          半圆/开曲线返回 false。
     */
    bool IsPeriodicU() const override;

    /** @return 构造期克隆的母线曲线 */
    const BpxCurve3d& Profile() const noexcept;

    /** @return 完整扫掠位移（底边到顶边） */
    const BpxVector3d& SweepVector() const noexcept;

    double FirstParameter() const noexcept;
    double LastParameter() const noexcept;

private:
    BpxHandle<BpxCurve3d> m_Profile;
    BpxVector3d m_SweepVector;
    double m_FirstParameter = 0.0;
    double m_LastParameter = 1.0;
    double m_ProfileStep = 1e-6;
};

}  // namespace BpxNsGeometry
#endif // BPX_GEOMETRY_LINEARSWEEPSURFACE_H_INCLUDED
