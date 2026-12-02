/**
 * @file    BpxConeSurface.h
 * @brief   无限圆锥面（BpxSurface3d 的具体实现）
 * @ingroup Geometry
 *
 * @details
 *   以 `origin` 为轴上 v=0 处圆心、单位化后的 `axisDirection` 为轴、`radius`
 *   为该处半径、`semiAngle` 为半顶角（母线与轴的夹角）：
 *   @f[ S(u,v) = O + (r + v\tan\alpha)(\cos u\,e_1 + \sin u\,e_2) + v\,k @f]
 *   其中 k 为单位轴，e1/e2 是垂直于 k 的正交单位基（构造期由 k 生成，
 *   e1 × e2 = k），α 为 `semiAngle`。
 *
 * @par 参数约定
 *   - `u`：绕轴角度（弧度），名义区间 `[0, 2π)`，周期 2π；
 *   - `v`：沿轴坐标（mm），`v = 0` 对应过 `origin` 的圆；无界，
 *     圆锥顶点位于 `v = -r / tan α`（α = 0 时退化为圆柱，无顶点）。
 *   - 参数越界照常求值，不做断言。
 *
 * @par 法向
 *   @f[ \mathbf{n}(u,\alpha) \propto \cos(u)\,e_1 + \sin(u)\,e_2 - \tan\alpha\,k @f]
 *   即沿母线外法向的解析式，与 v 无关，无差分误差。
 *
 * @par 构造不变式（违反即抛 std::invalid_argument）
 *   半径有限且 > 0；轴方向有限且非零；半顶角有限且 |α| < π/2；origin 有限。
 *
 * @note  alpha = 0 的圆锥与同半径圆柱几何等价：STEP 允许半顶角为 0，
 *        这里照实建模而不改判成圆柱，保证往返读写类型不丢。
 */
#ifndef BPX_GEOMETRY_CONESURFACE_H_INCLUDED
#define BPX_GEOMETRY_CONESURFACE_H_INCLUDED

#include "BpxSurface3d.h"
#include "BpxNs.h"

namespace BpxNsGeometry
{

class BpxConeSurface final : public BpxSurface3d
{
public:
    /**
     * @brief 构造圆锥面
     * @param origin        轴上一点（v=0 处的圆心）
     * @param axisDirection 轴方向（不必单位化，构造期会单位化）
     * @param radius        v=0 处的半径（> 0）
     * @param semiAngle     半顶角（弧度，|α| < π/2；正值为随 v 增大而张开）
     * @throw std::invalid_argument 参数越界
     */
    BpxConeSurface(
        const BpxPoint3d& origin,
        const BpxVector3d& axisDirection,
        double radius,
        double semiAngle);

    /** @brief 析构（基类虚析构） */
    ~BpxConeSurface() override = default;

    /** @brief 求参数 (u,v) 处的点 */
    BpxPoint3d Value(double u, double v) const override;

    /** @brief 求参数 (u,v) 处的单位法向（与 v 无关） */
    BpxVector3d Normal(double u, double v) const override;

    /** @brief 深拷贝（按值复制） */
    BpxHandle<BpxSurface3d> Clone() const override;

    /** @brief 名义参数域：`[0,2π] × [0,1]` */
    void ParameterDomain(
        double& uMin,
        double& uMax,
        double& vMin,
        double& vMax) const override;

    /**
     * @brief 反算圆锥参数
     * @details 由 `(p−O)·k` 得轴向、径向长度 `rho` 得
     *          `v = (rho − r)/tan α`（α = 0 时退回 `v = (p−O)·k`），
     *          `u = atan2(径向在 e2 的投影, 径向在 e1 的投影)` 归一化到 [0,2π)。
     */
    bool Project(
        const BpxPoint3d& point,
        double& u,
        double& v) const override;

    /// u 为绕轴角度，周期 2π
    bool IsPeriodicU() const override;
    bool IsPeriodicV() const override;

    const BpxPoint3d& Origin() const noexcept;
    const BpxVector3d& AxisDirection() const noexcept;
    const BpxVector3d& UDirection() const noexcept;
    const BpxVector3d& VDirection() const noexcept;
    double Radius() const noexcept;
    double SemiAngle() const noexcept;

private:
    BpxPoint3d m_Origin;          ///< v=0 处圆心
    BpxVector3d m_Axis;           ///< 单位轴 k
    BpxVector3d m_UDirection;     ///< 角度 0 方向的单位径向 e1
    BpxVector3d m_VDirection;     ///< e2 = k × e1
    double m_Radius = 0.0;        ///< v=0 处半径
    double m_SemiAngle = 0.0;     ///< 半顶角 α
    double m_Tangent = 0.0;       ///< tan α
};

}  // namespace BpxNsGeometry
#endif  // BPX_GEOMETRY_CONESURFACE_H_INCLUDED
