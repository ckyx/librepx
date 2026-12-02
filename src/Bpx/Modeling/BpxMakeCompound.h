#ifndef BPX_MODELING_MAKECOMPOUND_H_INCLUDED
#define BPX_MODELING_MAKECOMPOUND_H_INCLUDED

#include "BpxMakeShape.h"
#include "BpxTypedShape.h"

#include <vector>
#include "BpxNs.h"

namespace BpxNsModeling
{

/**
 * @brief 复合体建模器：若干任意形状 → Compound
 * @ingroup Modeling
 *
 * @details
 *   子形状允许来自不同图（各自的句柄被复合体持有），因此跨图组合合法；
 *   空列表返回空结果（`Make()` 报 EmptyShape），含空形状抛 `std::invalid_argument`；
 *   不去重、不校验子形状之间是否重叠。
 *
 *   只保存参数并装配：实体创建全部落到新建的 `BpxTpGraph`，
 *   构造完成后输入形状可以销毁。
 */
class BpxMakeCompound final : public BpxMakeShape
{
public:
    /**
     * @brief 由形状列表构造复合体
     * @param shapes 子形状列表；可跨图，不能含空形状
     * @throw std::invalid_argument 列表中存在空形状
     */
    explicit BpxMakeCompound(std::vector<BpxShape> shapes);

    /// 类型化结果：空列表返回 EmptyShape，句柄类型不符返回 InvalidTopology
    BpxResult<BpxCompound> Make() const noexcept
    {
        return this->MakeAs<BpxCompound>();
    }
};

}  // namespace BpxNsModeling
#endif  // BPX_MODELING_MAKECOMPOUND_H_INCLUDED
