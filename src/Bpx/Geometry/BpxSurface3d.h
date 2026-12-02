#ifndef BPX_GEOMETRY_SURFACE3D_H_INCLUDED
#define BPX_GEOMETRY_SURFACE3D_H_INCLUDED

#include "BpxHandle.h"
#include "BpxPoint3d.h"
#include "BpxVector3d.h"

#include <memory>
#include "BpxNs.h"

namespace BpxNsGeometry
{

class BpxSurface3d : public BpxRefCounted
{
public:

    virtual ~BpxSurface3d() = default;

    // 根据曲面参数 u、v 计算三维空间中的点
    virtual BpxPoint3d Value(
        double u,
        double v
    ) const = 0;

    // 计算曲面在参数位置处的法向量
    virtual BpxVector3d Normal(
        double u,
        double v
    ) const = 0;

    // 多态深拷贝
    virtual BpxHandle<BpxSurface3d> Clone() const = 0;

    /**
     * @brief 曲面的名义参数域
     * @param[out] uMin u 方向下界
     * @param[out] uMax u 方向上界
     * @param[out] vMin v 方向下界
     * @param[out] vMax v 方向上界
     * @note  默认实现为 `[0,1] × [0,1]`（与 BpxPlaneSurface 的参数约定一致）。
     *        派生曲面按自己的自然参数化覆盖：例如圆柱 u∈[0,2π]、
     *        球面 v∈[0,π]。这只是**名义**参数域，`Value`/`Normal` 仍允许在
     *        域外求值（是否外延由具体曲面决定），本接口不施加断言。
     */
    virtual void ParameterDomain(
        double& uMin,
        double& uMax,
        double& vMin,
        double& vMax) const;

    /**
     * @brief 把空间点反算到参数域（用于线框裁剪）
     * @param point 待投影点
     * @param[out] u 参数 u
     * @param[out] v 参数 v
     * @return 成功返回 true 并写出有限参数；无解析反算能力的曲面默认返回 false
     * @note  这是**最近点/参数反算**语义：点不要求严格落在曲面上。默认实现返回
     *        false，调用方（如可视化裁剪）应退回整张参数 patch。
     */
    virtual bool Project(
        const BpxPoint3d& point,
        double& u,
        double& v) const;

    /// u 参数是否按参数域宽度周期（例如圆柱/球面的 2π）；默认 false
    virtual bool IsPeriodicU() const;

    /// v 参数是否按参数域宽度周期（例如圆环面/旋转面的 2π）；默认 false
    virtual bool IsPeriodicV() const;

    /**
     * @brief 曲面是否退化为平面
     * @return 平面返回 true；其余曲面默认返回 false
     * @note  只作为**网格化路径选择**的提示（平面走二维投影），不参与裁剪
     *        判定。参数平面由 BpxPlaneSurface 覆盖为 true；解析曲面即使几何上
     *        恰好平面化（例如退化的 Bezier 曲面）也按 false 处理，由
     *        BpxTraitsAnalyzer 的采样判据兜底。
     */
    virtual bool IsPlanar() const;
};

}  // namespace BpxNsGeometry
#endif // BPX_GEOMETRY_SURFACE3D_H_INCLUDED
