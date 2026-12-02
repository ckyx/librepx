/**
 * @file    BpxPlaneSurface.h
 * @brief   参数平面（由基点与两个方向定义）
 * @ingroup Geometry
 *
 * @details
 *   参数方程为
 *   @f[ S(u,v) = O + u \cdot U + v \cdot V @f]
 *   U、V 不要求单位化，因此参数 (u,v) 与实际距离之间差一个模长因子；
 *   法向为 U × V 单位化后的结果，全平面恒定。
 *
 * @par 构造期不变式（违反即抛 std::invalid_argument）
 *   U 与 V 不得平行，判定方式为 |U × V| <= 1e-12。
 *   该阈值是绝对量：U、V 本身模长越小，越容易误判为平行，调用方应避免
 *   传入量级远小于毫米的方向向量。
 *
 * @par 所有权
 *   三个方向与基点均按值持有，与外部的源对象解耦；对象构造后不可变。
 */
#ifndef BPX_GEOMETRY_PLANESURFACE_H_INCLUDED
#define BPX_GEOMETRY_PLANESURFACE_H_INCLUDED

#include "BpxSurface3d.h"

#include <memory>
#include "BpxNs.h"

namespace BpxNsGeometry
{

class BpxPlaneSurface final : public BpxSurface3d
{
public:
    /**
     * @brief 构造平面
     * @param origin     平面上的一点（基点）
     * @param uDirection 参数 u 的走向，不得为零向量或与 vDirection 平行
     * @param vDirection 参数 v 的走向，同上
     * @throw std::invalid_argument U 与 V 平行
     */
    BpxPlaneSurface(const BpxPoint3d& origin,
                    const BpxVector3d& uDirection,
                    const BpxVector3d& vDirection);

    /** @brief 析构（基类虚析构，支持多态删除） */
    ~BpxPlaneSurface() override = default;

    /**
     * @brief  按参数求点
     * @return O + u·U + v·V
     */
    BpxPoint3d Value(double u, double v) const override;

    /**
     * @brief  求法向量
     * @return 单位化后的 U × V，与 (u,v) 无关
     */
    BpxVector3d Normal(double u, double v) const override;

    /** @brief 多态深拷贝，返回独立的平面对象 */
    BpxHandle<BpxSurface3d> Clone() const override;

    /**
     * @brief 反算平面参数
     * @details 解 2×2 线性系统 `[U V]ᵀ[U V]·(u,v) = [U V]ᵀ·(point−O)`；
     *          即把点正交投影到平面后取参数。对有限点总返回 true。
     */
    bool Project(
        const BpxPoint3d& point,
        double& u,
        double& v) const override;

    /// 平面参数不周期
    bool IsPeriodicU() const override;
    bool IsPeriodicV() const override;

    /// 参数平面恒为平面
    bool IsPlanar() const override;

    /// 基点 O
    const BpxPoint3d& Origin() const noexcept;

    /// 参数 u 的走向（未单位化，与构造入参一致）
    const BpxVector3d& UDirection() const noexcept;

    /// 参数 v 的走向（未单位化，与构造入参一致）
    const BpxVector3d& VDirection() const noexcept;

    /// 构造期算好的单位法向 U × V 归一化
    const BpxVector3d& NormalDirection() const noexcept;

private:
    BpxPoint3d m_Origin;       ///< 基点
    BpxVector3d m_UDirection;  ///< u 走向
    BpxVector3d m_VDirection;  ///< v 走向
    BpxVector3d m_Normal;      ///< 构造期算好的单位法向
};

}  // namespace BpxNsGeometry
#endif // BPX_GEOMETRY_PLANESURFACE_H_INCLUDED
