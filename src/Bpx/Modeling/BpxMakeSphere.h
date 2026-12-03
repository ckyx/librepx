#ifndef BPX_MODELING_MAKESPHERE_H_INCLUDED
#define BPX_MODELING_MAKESPHERE_H_INCLUDED

#include "BpxMakeShape.h"
#include "BpxPoint3d.h"
#include "BpxTypedShape.h"
#include "BpxNs.h"

namespace BpxNsModeling
{

/**
 * @class BpxMakeSphere
 * @brief 球体建模器（解析球面）
 * @ingroup Modeling
 *
 * 不再用经纬网格多面体逼近：内部构造一条**经线**（半个大圆，从北极到南极），
 * 交给 `BpxMakeRevolution` 绕极轴转一整周，得到
 *   - 1 条经线边（接缝，同一张面正反各用一次）；
 *   - 2 个极点顶点（环边退化为零，不生成环）；
 *   - 1 张 `BpxRevolutionSurface` 侧面，整周无端盖。
 *
 * 曲面是精确的球面，顶点与边都落在球面上，只有坐标是数值。
 *
 * @par 调用方式
 * - `BpxMakeSphere(radius)`：球心在原点；
 * - `BpxMakeSphere(center, radius)`：球心在 center。
 */
class BpxMakeSphere final : public BpxMakeShape
{
public:
    /// 球心在原点
    /// @throw std::invalid_argument radius 非正/非有限
    explicit BpxMakeSphere(double radius);

    /// 球心在 center，极轴为 +Z
    /// @throw std::invalid_argument radius 非正/非有限
    BpxMakeSphere(const BpxPoint3d& center, double radius);

    /// 类型化结果：失败时为 EmptyShape / InvalidTopology / InvalidInput
    BpxResult<BpxSolid> Make() const noexcept
    {
        return this->MakeAs<BpxSolid>();
    }
};

}  // namespace BpxNsModeling
#endif  // BPX_MODELING_MAKESPHERE_H_INCLUDED
