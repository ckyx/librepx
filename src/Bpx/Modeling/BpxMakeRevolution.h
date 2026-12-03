#ifndef BPX_MODELING_MAKEREVOLUTION_H_INCLUDED
#define BPX_MODELING_MAKEREVOLUTION_H_INCLUDED

#include "BpxMakeShape.h"
#include "BpxPoint3d.h"
#include "BpxTypedShape.h"
#include "BpxVector3d.h"
#include "BpxNs.h"

namespace BpxNsModeling
{

/**
 * @class BpxMakeRevolution
 * @brief 旋转（回转）建模器
 * @ingroup Modeling
 *
 * 平面轮廓绕固定轴旋转 `angle` 弧度：
 * - 整周（默认 2π）：只有侧面，没有端盖；轮廓端点落在轴上时退化成极点；
 * - 部分角：两侧补平面端盖。
 *
 * @par 调用
 * ```cpp
 * BpxShape shaft = BpxMakeRevolution(profile, BpxPoint3d(0,0,0),
 *                                    BpxVector3d(0,0,1)).Shape();
 * ```
 * 角度默认 2π；`angle` 必须落在 (0, 2π]。
 */
class BpxMakeRevolution final : public BpxMakeShape
{
public:
    /**
     * @brief 构造旋转体
     * @param profile 闭合线框/面（可带内环），或两端落在轴上的开口链（仅整周）
     * @param axisOrigin 轴上一点
     * @param axisDirection 轴方向
     * @param angleRadians 旋转角（弧度），默认整周
     * @throw std::invalid_argument 轮廓、轴或角度非法
     */
    BpxMakeRevolution(
        const BpxShape& profile,
        const BpxPoint3d& axisOrigin,
        const BpxVector3d& axisDirection,
        double angleRadians = 6.283185307179586476925286766559005768);

    /// 类型化结果：失败时为 EmptyShape / InvalidTopology / InvalidInput
    BpxResult<BpxSolid> Make() const noexcept
    {
        return this->MakeAs<BpxSolid>();
    }
};

}  // namespace BpxNsModeling
#endif  // BPX_MODELING_MAKEREVOLUTION_H_INCLUDED
