/**
 * @file    BpxSphereSurface.h
 * @brief   球面（BpxSurface3d 的具体实现）
 * @ingroup Geometry
 *
 * @details
 *   以 `center` 为球心、`radius` 为半径：
 *   @f[ S(u,v) = C + r\left(\sin v\cos u,\ \sin v\sin u,\ \cos v\right) @f]
 *   世界坐标的 +Z 轴作为球面的极轴。
 *
 * @par 参数约定
 *   - `u`：经度（弧度），绕 +Z 轴，名义区间 `[0, 2π)`；
 *   - `v`：纬度/极角（弧度），从 +Z 轴量起，名义区间 `[0, π]`；
 *     `v = 0` 为北极 `C + (0,0,r)`，`v = π/2` 为赤道，`v = π` 为南极；
 *   - 参数越界照常求值（三角函数延拓），不做断言；两极处 u 退化。
 *
 * @par 法向
 *   @f[ \mathbf{n} = (S(u,v) - C)/r @f]
 *   即单位外向法向；解析计算，无差分误差。
 *
 * @par 构造不变式（违反即抛 std::invalid_argument）
 *   半径有限且 > 0；球心坐标有限。
 */
#ifndef BPX_GEOMETRY_SPHERESURFACE_H_INCLUDED
#define BPX_GEOMETRY_SPHERESURFACE_H_INCLUDED

#include "BpxSurface3d.h"
#include "BpxNs.h"

namespace BpxNsGeometry
{

class BpxSphereSurface final : public BpxSurface3d
{
public:
    /**
     * @brief 构造球面
     * @param center 球心
     * @param radius 半径（> 0）
     * @throw std::invalid_argument 半径非正或球心非有限
     */
    BpxSphereSurface(
        const BpxPoint3d& center,
        double radius);

    /** @brief 析构（基类虚析构） */
    ~BpxSphereSurface() override = default;

    /**
     * @brief 求参数 (u,v) 处的点
     * @param u 经度（弧度），名义区间 [0,2π)
     * @param v 极角（弧度），名义区间 [0,π]，从 +Z 轴量起
     */
    BpxPoint3d Value(double u, double v) const override;

    /**
     * @brief 求参数 (u,v) 处的单位法向
     * @return 单位外向法向 (Value - center) / radius
     */
    BpxVector3d Normal(double u, double v) const override;

    /** @brief 深拷贝（按值复制） */
    BpxHandle<BpxSurface3d> Clone() const override;

    /** @brief 名义参数域：`[0,2π] × [0,π]` */
    void ParameterDomain(
        double& uMin,
        double& uMax,
        double& vMin,
        double& vMax) const override;

    /**
     * @brief 反算球面参数
     * @details 以 `(p−C)/|p−C|` 为方向：`v = acos(clamp(z,-1,1))`，
     *          `u = atan2(y,x)`（归一化到 [0,2π)）。点与球心重合时返回 false。
     */
    bool Project(
        const BpxPoint3d& point,
        double& u,
        double& v) const override;

    /// u 为经度，周期 2π；v 为极角 [0,π]，不周期
    bool IsPeriodicU() const override;
    bool IsPeriodicV() const override;

    /// 球心 C
    const BpxPoint3d& Center() const noexcept;

    /// 半径（> 0）
    double Radius() const noexcept;

private:
    BpxPoint3d m_Center;   ///< 球心
    double m_Radius = 0.0; ///< 半径
};

}  // namespace BpxNsGeometry
#endif  // BPX_GEOMETRY_SPHERESURFACE_H_INCLUDED
