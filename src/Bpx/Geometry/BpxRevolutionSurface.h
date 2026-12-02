/**
 * @file    BpxRevolutionSurface.h
 * @brief   旋转曲面：把一条三维曲线绕固定轴旋转（BpxSurface3d 的具体实现）
 * @ingroup Geometry
 *
 * @details
 *   设 profile 为 @f$C(u)@f$，轴经过 `axisOrigin`、单位方向为 k，则
 *   @f[ S(u,v) = \operatorname{Rot}_{k}(C(u)-\text{axisOrigin},\,v)
 *               + \text{axisOrigin} @f]
 *   即把曲线上的点绕轴按右手定则旋转 v 弧度。曲线在构造期通过
 *   `BpxCurve3d::Clone()` 复制一份并持有其句柄，调用方的曲线对象之后可以销毁。
 *
 * @par 参数约定
 *   - `u`：profile 曲线的参数，取值范围由曲线自身决定（例如 BpxLine3d 的
 *     [0,1] 段由边/调用方限定）；本类不做参数域断言；
 *   - `v`：绕轴旋转角（弧度），名义区间 `[0, 2π)`，右手定则；
 *   - 参数越界照常求值（曲线外延 + 旋转的周期延拓）。
 *
 * @par 法向
 *   `Normal(u,v)` 用参数空间中心差分求两个偏导（步长固定 1e-6），再叉积并
 *   单位化：
 *   @f[ \mathbf{n} = \frac{\partial S/\partial u \times \partial S/\partial v}
 *       {\lVert \partial S/\partial u \times \partial S/\partial v \rVert}. @f]
 *   选择差分而非解析式，是因为 profile 可能是任意 BpxCurve3d 实现，无法假设
 *   其导数接口。差分法向的典型误差在 1e-10 量级，测试按 1e-5 容差使用。
 *   若 profile 在该参数处速度为零，或点正好落在轴上（旋转退化），叉积为零，
 *   此时返回零向量（与 BpxVector3d::Normalized 的零向量约定一致）。
 *
 * @par 构造不变式（违反即抛 std::invalid_argument）
 *   轴原点坐标有限；轴方向有限且非零；profile 的 `Clone()` 必须返回非空句柄。
 */
#ifndef BPX_GEOMETRY_REVOLUTIONSURFACE_H_INCLUDED
#define BPX_GEOMETRY_REVOLUTIONSURFACE_H_INCLUDED

#include "BpxCurve3d.h"
#include "BpxSurface3d.h"
#include "BpxNs.h"

namespace BpxNsGeometry
{

class BpxRevolutionSurface final : public BpxSurface3d
{
public:
    /**
     * @brief 构造旋转曲面
     * @param profile       母线曲线（构造期 Clone，原对象可随后销毁）
     * @param axisOrigin    轴上一点
     * @param axisDirection 轴方向（不必单位化，构造期会单位化）
     * @throw std::invalid_argument 轴为零/非有限、轴原点非有限，或 profile 克隆失败
     */
    BpxRevolutionSurface(
        const BpxCurve3d& profile,
        const BpxPoint3d& axisOrigin,
        const BpxVector3d& axisDirection);

    /** @brief 析构（基类虚析构） */
    ~BpxRevolutionSurface() override = default;

    /**
     * @brief 求参数 (u,v) 处的点
     * @param u profile 曲线参数
     * @param v 绕轴旋转角（弧度），名义区间 [0,2π)
     */
    BpxPoint3d Value(double u, double v) const override;

    /**
     * @brief 求参数 (u,v) 处的单位法向
     * @return 中心差分偏导叉积单位化；退化点返回零向量
     */
    BpxVector3d Normal(double u, double v) const override;

    /** @brief 深拷贝（profile 句柄共享同一不可变曲线） */
    BpxHandle<BpxSurface3d> Clone() const override;

    /// 母线的只读视图（曲面内部持有其克隆，调用方不得保存引用生命周期之外）
    const BpxCurve3d& Profile() const noexcept;

    /// 旋转轴上的一点
    const BpxPoint3d& AxisOrigin() const noexcept;

    /// 单位旋转轴
    const BpxVector3d& AxisDirection() const noexcept;

    /** @brief 名义参数域：`[0,1] × [0,2π]` */
    void ParameterDomain(
        double& uMin,
        double& uMax,
        double& vMin,
        double& vMax) const override;

    /**
     * @brief 反算旋转面参数（数值逆解）
     * @details v 由绕轴角度差得到；u 通过在 [uMin,uMax] 上均匀采样 1024 个
     *          profile 参数、比较轴向与径向距离（最近点）求得，属于近似逆解。
     *          点落在轴上时 v 取 0。失败（非有限输入/无法采样）返回 false。
     */
    bool Project(
        const BpxPoint3d& point,
        double& u,
        double& v) const override;

    /// u 为 profile 参数，不周期；v 为旋转角，周期 2π
    bool IsPeriodicU() const override;
    bool IsPeriodicV() const override;

private:
    BpxHandle<BpxCurve3d> m_Profile;  ///< 克隆后的母线曲线
    BpxPoint3d m_AxisOrigin;          ///< 轴上一点
    BpxVector3d m_AxisDirection;      ///< 单位轴
};

}  // namespace BpxNsGeometry
#endif  // BPX_GEOMETRY_REVOLUTIONSURFACE_H_INCLUDED
