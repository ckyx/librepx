#ifndef BPX_MODELING_MAKEEXTRUSION_H_INCLUDED
#define BPX_MODELING_MAKEEXTRUSION_H_INCLUDED

#include "BpxMakeShape.h"
#include "BpxTypedShape.h"
#include "BpxVector3d.h"
#include "BpxNs.h"

namespace BpxNsModeling
{

/**
 * @brief 线性拉伸建模器：平面闭合 Wire/Face → Solid
 * @ingroup Modeling
 *
 * @details
 *   输入一个闭合、共面的 Wire 或 Face（Face 的内环作为孔），沿给定位移拉伸，
 *   生成一个自包含的 BpxTpGraph：
 *
 *   - 底面与顶面使用同一个平面参数域，顶面平面整体平移；
 *   - 每条轮廓边生成一张 `BpxLinearSweepSurface` 侧面，支持直线、圆、Bézier、
 *     NURBS 等任意曲线；
 *   - 轮廓在底/顶面及侧墙之间共享顶点与边，回读或邻接查询不会把同一实体重复。
 *
 *   拉伸结果不依赖输入 Maker 的图：所有实体复制到新图，输入形状可在构造后销毁。
 *
 *   本类只保存构造参数并转发：位移换算与建模实现在
 *   `src/Bpx/Algorithms/BpxExtrudeAlgo.h`，由 `Bpx.Algorithms` 模块提供。
 */
class BpxMakeExtrusion final : public BpxMakeShape
{
public:
    /**
     * @brief 方向 + 高度拉伸
     * @param profile    闭合 Wire 或 Face（必须是平面轮廓）
     * @param direction  拉伸方向（不必单位化，不能为零）
     * @param height     拉伸高度（> 0，mm）
     * @throw std::invalid_argument 轮廓类型/闭合性/共面性不满足，或方向/高度非法
     */
    BpxMakeExtrusion(
        const BpxShape& profile,
        const BpxVector3d& direction,
        double height);

    /**
     * @brief 直接用完整位移向量拉伸
     * @param profile     闭合 Wire 或 Face（必须是平面轮廓）
     * @param displacement 底边到顶边的完整位移（非零、有限）
     * @throw std::invalid_argument 轮廓或位移非法
     */
    BpxMakeExtrusion(
        const BpxShape& profile,
        const BpxVector3d& displacement);

    /// 类型化结果：失败时为 EmptyShape / InvalidTopology
    BpxResult<BpxSolid> Make() const noexcept
    {
        return this->MakeAs<BpxSolid>();
    }
};

}  // namespace BpxNsModeling
#endif // BPX_MODELING_MAKEEXTRUSION_H_INCLUDED
