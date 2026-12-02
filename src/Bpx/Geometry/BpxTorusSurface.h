/**
 * @file    BpxTorusSurface.h
 * @brief   圆环面（BpxSurface3d 的具体实现）
 * @ingroup Geometry
 *
 * @details
 *   以 `center` 为环心、单位化后的 `axisDirection` 为主轴，主半径 R、管半径 r：
 *   @f[ S(u,v) = C + (R + r\cos v)(\cos u\,e_1 + \sin u\,e_2)
 *               + r\sin v\,k @f]
 *   其中 k 为单位主轴，e1/e2 是垂直于 k 的正交单位基（e1 × e2 = k）。
 *
 * @par 参数约定
 *   - `u`：绕主轴的方位角（弧度），名义区间 `[0, 2π)`；
 *   - `v`：绕管截面的角度（弧度），名义区间 `[0, 2π)`；
 *     `v = 0` 为外侧赤道（距主轴 R+r），`v = π/2` 为主轴正方向一侧，
 *     `v = π` 为内侧赤道（距主轴 R-r）；
 *   - 参数越界照常求值（三角函数延拓），不做断言。
 *
 * @par 法向
 *   令径向单位 @f$\rho(u)=\cos u\,e_1+\sin u\,e_2@f$，则
 *   @f[ \mathbf{n}(u,v) = \cos v\,\rho(u) + \sin v\,k @f]
 *   即从管中心线指向表面的单位外向法向；解析计算，无差分误差。
 *   当 r > R 时环面自交，公式仍按同一参数化给出方向。
 *
 * @par 构造不变式（违反即抛 std::invalid_argument）
 *   主半径与管半径均有限且 > 0；主轴有限且非零；圆心坐标有限。
 *   （本实现不强制 R > r，只要求两者都为正。）
 */
#ifndef BPX_GEOMETRY_TORUSSURFACE_H_INCLUDED
#define BPX_GEOMETRY_TORUSSURFACE_H_INCLUDED

#include "BpxSurface3d.h"
#include "BpxNs.h"

namespace BpxNsGeometry
{

class BpxTorusSurface final : public BpxSurface3d
{
public:
    /**
     * @brief 构造圆环面
     * @param center        环心
     * @param axisDirection 主轴方向（不必单位化，构造期会单位化）
     * @param majorRadius   主半径 R（> 0）
     * @param minorRadius   管半径 r（> 0）
     * @throw std::invalid_argument 半径非正、轴为零/非有限、环心非有限
     */
    BpxTorusSurface(
        const BpxPoint3d& center,
        const BpxVector3d& axisDirection,
        double majorRadius,
        double minorRadius);

    /** @brief 析构（基类虚析构） */
    ~BpxTorusSurface() override = default;

    /**
     * @brief 求参数 (u,v) 处的点
     * @param u 绕主轴的方位角（弧度），名义区间 [0,2π)
     * @param v 绕管截面的角度（弧度），名义区间 [0,2π)
     */
    BpxPoint3d Value(double u, double v) const override;

    /**
     * @brief 求参数 (u,v) 处的单位法向
     * @return 从管中心线指向表面的单位外向法向
     */
    BpxVector3d Normal(double u, double v) const override;

    /** @brief 深拷贝（按值复制） */
    BpxHandle<BpxSurface3d> Clone() const override;

    /** @brief 名义参数域：`[0,2π] × [0,2π]` */
    void ParameterDomain(
        double& uMin,
        double& uMax,
        double& vMin,
        double& vMax) const override;

    /**
     * @brief 反算圆环参数
     * @details `u = atan2(dot(d,e2), dot(d,e1))`；令轴向分量
     *          `a = dot(d,k)`、径向长度 `ρ = |d − a·k|`，则
     *          `v = atan2(a, ρ − R)`。结果归一化到 [0,2π)；环心处返回 false。
     */
    bool Project(
        const BpxPoint3d& point,
        double& u,
        double& v) const override;

    /// u、v 都是绕轴角度，均周期 2π
    bool IsPeriodicU() const override;
    bool IsPeriodicV() const override;

    /// 环心 C（与 Origin() 同义）
    const BpxPoint3d& Origin() const noexcept;
    const BpxPoint3d& Center() const noexcept;

    /// 单位主轴 k
    const BpxVector3d& AxisDirection() const noexcept;

    /// 方位角 0 方向的单位径向 e1
    const BpxVector3d& UDirection() const noexcept;

    /// e2 = k × e1
    const BpxVector3d& VDirection() const noexcept;

    /// 主半径 R（环心到管轴线）
    double MajorRadius() const noexcept;

    /// 管半径 r
    double MinorRadius() const noexcept;

private:
    BpxPoint3d m_Center;       ///< 环心
    BpxVector3d m_Axis;        ///< 单位主轴 k
    BpxVector3d m_UDirection;  ///< 方位角 0 方向的单位径向 e1
    BpxVector3d m_VDirection;  ///< e2 = k × e1
    double m_MajorRadius = 0.0; ///< 主半径 R
    double m_MinorRadius = 0.0; ///< 管半径 r
};

}  // namespace BpxNsGeometry
#endif  // BPX_GEOMETRY_TORUSSURFACE_H_INCLUDED
