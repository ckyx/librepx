
#include "BpxTpCompound.h"

#include <stdexcept>
#include <utility>
#include "BpxNs.h"

namespace BpxNsTopology
{

BpxTpCompound::BpxTpCompound(BpxId id, BpxGraphToken graphToken)
    : BpxTpShape(BpxShapeType::Compound, id, BpxOrientation::Forward, graphToken)
{
    if (id == 0)
    {
        throw std::invalid_argument(
            "Compound ID cannot be zero"
        );
    }
}

BpxId BpxTpCompound::Id() const noexcept
{
    return m_Id;
}

void BpxTpCompound::AddShape(BpxHandle<BpxTpShape> shape)
{
    // 句柄决定所有权：存储传入拥有句柄，复合体存活期间保活该子形状。
    if (shape.IsNull())
    {
        throw std::invalid_argument(
            "BpxTpCompound: child shape is null."
        );
    }

    if (shape->IsNull())
    {
        throw std::invalid_argument(
            "BpxTpCompound: child shape is null."
        );
    }

    if (shape.Get() == this)
    {
        throw std::invalid_argument(
            "BpxTpCompound: cannot add itself as a child shape."
        );
    }

    m_Shapes.push_back(std::move(shape));
}

void BpxTpCompound::AddShape(const BpxTpShape& shape)
{
    // 借用：只登记引用，不转移所有权。
    AddShape(BpxHandle<BpxTpShape>(
        const_cast<BpxTpShape*>(&shape), BpxBorrowTag::Borrow));
}

const std::vector<BpxHandle<BpxTpShape>>& BpxTpCompound::Shapes() const noexcept
{
    return m_Shapes;
}

std::size_t BpxTpCompound::ShapeCount() const noexcept
{
    return m_Shapes.size();
}

const BpxTpShape& BpxTpCompound::GetShape(std::size_t index) const
{
    return *m_Shapes.at(index);
}

bool BpxTpCompound::IsEmpty() const noexcept
{
    return m_Shapes.empty();
}

void BpxTpCompound::Reverse()
{
    // 子形状是共享的，级联翻转会改变其他引用者看到的朝向，因此只翻自身标记。
    BpxTpShape::Reverse();
}
}  // namespace BpxNsTopology

