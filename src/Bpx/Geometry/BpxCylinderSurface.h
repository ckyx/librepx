/**
 * @file    BpxCylinderSurface.h
 * @brief   无限圆柱面（BpxSurface3d 的具体实现）
 * @ingroup Geometry
 *
 * @details
 *   以 `origin` 为轴上一点、单位化后的 `axisDirection` 为轴，半径 `radius`：
 *   @f[ S(u,v) = O + r\cos(u)\,e_1 + r\sin(u)\,e_2 + v\,k @f]
 *   其中 k 为单位轴，e1/e2 是垂直于 k 的正交单位基（构造期由 k 生成，
 *   e1 × e2 = k）。
 *
 * @par 参数约定
 *   - `u`：绕轴角度（弧度），名义区间 `[0, 2π)`，周期 2π；
 *   - `v`：沿轴坐标（mm），`v = 0` 对应过 `origin` 的横截面；无界；
 *   - 参数越界照常求值（三角函数的周期延拓 / 轴向线性延拓），不做断言。
 *
 * @par 法向
 *   @f[ \mathbf{n}(u) = \cos(u)\,e_1 + \sin(u)\,e_2 @f]
 *   即背离轴的单位径向（外向），与 v 无关；解析计算，无差分误差。
 *
 * @par 构造不变式（违反即抛 std::invalid_argument）
 *   半径有限且 > 0；轴方向有限且非零；origin 坐标有限。
 */
#ifndef BPX_GEOMETRY_CYLINDERSURFACE_H_INCLUDED
#define BPX_GEOMETRY_CYLINDERSURFACE_H_INCLUDED

#include "BpxSurface3d.h"
#include "BpxNs.h"

namespace BpxNsGeometry
{

class BpxCylinderSurface final : public BpxSurface3d
{
public:
    /**
     * @brief 构造圆柱面
     * @param origin        轴上一点（v=0 的横截面中心）
     * @param axisDirection 轴方向（不必单位化，构造期会单位化）
     * @param radius        半径（> 0）
     * @throw std::invalid_argument 半径非正、轴为零/非有限、origin 非有限
     */
    BpxCylinderSurface(
        const BpxPoint3d& origin,
        const BpxVector3d& axisDirection,
        double radius);

    /** @brief 析构（基类虚析构） */
    ~BpxCylinderSurface() override = default;

    /**
     * @brief 求参数 (u,v) 处的点
     * @param u 绕轴角度（弧度），名义区间 [0,2π)
     * @param v 沿轴坐标（mm）
     */
    BpxPoint3d Value(double u, double v) const override;

    /**
     * @brief 求参数 (u,v) 处的单位法向
     * @return 背离轴的径向单位向量（与 v 无关）
     */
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
     * @brief 反算圆柱参数
     * @details `u = atan2(dot(p−O,e2), dot(p−O,e1))`（归一化到 [0,2π)），
     *          `v = dot(p−O,k)`。对任意有限点成功。
     */
    bool Project(
        const BpxPoint3d& point,
        double& u,
        double& v) const override;

    /// u 为绕轴角度，周期 2π
    bool IsPeriodicU() const override;
    bool IsPeriodicV() const override;

    /// 轴上一点（v = 0 的横截面中心）
    const BpxPoint3d& Origin() const noexcept;

    /// 单位轴 k
    const BpxVector3d& AxisDirection() const noexcept;

    /// 角度 0 方向的单位径向 e1
    const BpxVector3d& UDirection() const noexcept;

    /// e2 = k × e1
    const BpxVector3d& VDirection() const noexcept;

    /// 半径（> 0）
    double Radius() const noexcept;

private:
    BpxPoint3d m_Origin;          ///< 轴上一点（v=0 横截面中心）
    BpxVector3d m_Axis;           ///< 单位轴 k
    BpxVector3d m_UDirection;     ///< 角度 0 方向的单位径向 e1
    BpxVector3d m_VDirection;     ///< e2 = k × e1
    double m_Radius = 0.0;        ///< 半径
};

}  // namespace BpxNsGeometry
#endif  // BPX_GEOMETRY_CYLINDERSURFACE_H_INCLUDED
