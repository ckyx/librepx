
#include "BpxTpShell.h"

#include <utility>
#include "BpxNs.h"

namespace BpxNsTopology
{

BpxTpShell::BpxTpShell(BpxId id, BpxGraphToken graphToken)
    : BpxTpShape(BpxShapeType::Shell, id, BpxOrientation::Forward, graphToken)
{
    if (m_Id == 0)
    {
        throw std::invalid_argument(
            "Shell ID cannot be zero"
        );
    }
}

BpxId BpxTpShell::Id() const noexcept
{
    return m_Id;
}

void BpxTpShell::AddFace(BpxHandle<BpxTpFace> face)
{
    // 句柄决定所有权：存储传入拥有句柄，壳存活期间保活该面。
    // 按对象地址判重，避免同一个面被壳登记两次。
    if (face.IsNull())
    {
        throw std::invalid_argument(
            "BpxTpShell: face cannot be null"
        );
    }

    for (const BpxHandle<BpxTpFace>& existing : m_Faces)
    {
        if (existing.Get() == face.Get())
        {
            throw std::invalid_argument(
                "Face already exists in Shell"
            );
        }
    }

    m_Faces.push_back(std::move(face));
}

void BpxTpShell::AddFace(const BpxTpFace& face)
{
    // 借用：只登记引用，不转移所有权。
    AddFace(BpxHandle<BpxTpFace>(
        const_cast<BpxTpFace*>(&face), BpxBorrowTag::Borrow));
}

const std::vector<BpxHandle<BpxTpFace>>& BpxTpShell::Faces() const noexcept
{
    return m_Faces;
}

std::size_t BpxTpShell::FaceCount() const noexcept
{
    return m_Faces.size();
}

const BpxTpFace& BpxTpShell::GetFace(std::size_t index) const
{
    return *m_Faces.at(index);
}

bool BpxTpShell::IsEmpty() const noexcept
{
    return m_Faces.empty();
}
}  // namespace BpxNsTopology

