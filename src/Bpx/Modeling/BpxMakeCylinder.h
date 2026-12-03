#ifndef BPX_MODELING_MAKECYLINDER_H_INCLUDED
#define BPX_MODELING_MAKECYLINDER_H_INCLUDED

#include "BpxMakeShape.h"
#include "BpxPoint3d.h"
#include "BpxTypedShape.h"
#include "BpxNs.h"

namespace BpxNsModeling
{

/**
 * @class BpxMakeCylinder
 * @brief 圆柱建模器：直径圆轮廓沿 +Z 拉伸
 * @ingroup Modeling
 *
 * 轮廓是一条闭合圆（`BpxCircle3d`），沿 +Z 拉伸得到实体：
 * 一张侧面（圆沿直线的线性扫掠面）加两张平面端盖。
 *
 * @par 调用方式
 * - `BpxMakeCylinder(radius, height)`：底面圆心在原点，轴线 +Z；
 * - `BpxMakeCylinder(baseCenter, radius, height)`：底面圆心在 baseCenter。
 */
class BpxMakeCylinder final : public BpxMakeShape
{
public:
    /// 底面圆心在原点，轴线 +Z
    /// @throw std::invalid_argument radius/height 非正
    BpxMakeCylinder(double radius, double height);

    /// 底面圆心在 baseCenter，轴线 +Z
    BpxMakeCylinder(
        const BpxPoint3d& baseCenter, double radius, double height);

    /// 类型化结果：失败时为 EmptyShape / InvalidTopology / InvalidInput
    BpxResult<BpxSolid> Make() const noexcept
    {
        return this->MakeAs<BpxSolid>();
    }
};

}  // namespace BpxNsModeling
#endif  // BPX_MODELING_MAKECYLINDER_H_INCLUDED
