
#include "BpxTpSolid.h"

#include <stdexcept>
#include <utility>
#include "BpxNs.h"

namespace BpxNsTopology
{

BpxTpSolid::BpxTpSolid(
    BpxId id,
    BpxHandle<BpxTpShell> outerShell,
    BpxGraphToken graphToken
)
: BpxTpShape(BpxShapeType::Solid, id, BpxOrientation::Forward, graphToken)
, m_OuterShell(std::move(outerShell))
{
    if (m_Id == 0)
    {
        throw std::invalid_argument(
            "Solid ID cannot be zero"
        );
    }

    if (m_OuterShell.IsNull())
    {
        throw std::invalid_argument(
            "BpxTpSolid: outer shell cannot be null"
        );
    }
}

BpxTpSolid::BpxTpSolid(
    BpxId id,
    const BpxTpShell& outerShell,
    BpxGraphToken graphToken
)
: BpxTpSolid(
    id,
    BpxHandle<BpxTpShell>(
        const_cast<BpxTpShell*>(&outerShell), BpxBorrowTag::Borrow),
    graphToken)
{
}

BpxId BpxTpSolid::Id() const noexcept
{
    return m_Id;
}

const BpxTpShell& BpxTpSolid::OuterShell() const noexcept
{
    return *m_OuterShell;
}

void BpxTpSolid::AddInnerShell(BpxHandle<BpxTpShell> innerShell)
{
    // 句柄决定所有权：存储传入拥有句柄，体存活期间保活该内壳。
    if (innerShell.IsNull())
    {
        throw std::invalid_argument(
            "BpxTpSolid: inner shell cannot be null"
        );
    }

    for (const BpxHandle<BpxTpShell>& existing : m_InnerShells)
    {
        if (existing.Get() == innerShell.Get())
        {
            throw std::invalid_argument(
                "Shell already exists in Solid"
            );
        }
    }

    if (m_OuterShell.Get() == innerShell.Get())
    {
        throw std::invalid_argument(
            "Shell already exists in Solid"
        );
    }

    m_InnerShells.push_back(std::move(innerShell));
}

void BpxTpSolid::AddInnerShell(const BpxTpShell& innerShell)
{
    // 借用：只登记引用，不转移所有权。
    AddInnerShell(BpxHandle<BpxTpShell>(
        const_cast<BpxTpShell*>(&innerShell), BpxBorrowTag::Borrow));
}

std::size_t BpxTpSolid::InnerShellCount() const noexcept
{
    return m_InnerShells.size();
}

const BpxTpShell& BpxTpSolid::GetInnerShell(std::size_t index) const
{
    return *m_InnerShells.at(index);
}
}  // namespace BpxNsTopology

