#ifndef BPX_MODELING_COMPOUNDMAKER_H_INCLUDED
#define BPX_MODELING_COMPOUNDMAKER_H_INCLUDED

#include "BpxTypedShape.h"
#include "BpxMaker.h"

#include <vector>

/// 复合体建模器：把若干已有形状（可跨图）打包成一个复合体
class BpxCompoundMaker final : public BpxMaker
{
public:
    /**
     * @brief 打包若干已有形状
     * @param shapes 子形状列表；复合体持拥有句柄，因此子形状可以来自不同的图
     * @throw std::invalid_argument 含空形状
     * @note  空列表保持为「无结果」，Make() 返回 EmptyShape。
     */
    explicit BpxCompoundMaker(std::vector<BpxShape> shapes);

    /// 类型化结果：空列表/空结果返回 EmptyShape
    BpxResult<BpxCompound> Make() const noexcept
    {
        return this->MakeAs<BpxCompound>();
    }
};

#endif  // BPX_MODELING_COMPOUNDMAKER_H_INCLUDED
