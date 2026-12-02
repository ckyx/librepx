
#include "BpxTpWire.h"

#include <algorithm>
#include <stdexcept>
#include <utility>
#include "BpxNs.h"

namespace BpxNsTopology
{

BpxTpWire::BpxTpWire(BpxId id, BpxGraphToken graphToken)
    : BpxTpShape(BpxShapeType::Wire, id, BpxOrientation::Forward, graphToken)
{
    if (id == 0)
    {
        throw std::invalid_argument(
            "Wire ID cannot be zero"
        );
    }
}

BpxId BpxTpWire::Id() const noexcept
{
    return m_Id;
}

void BpxTpWire::AddCoEdge(BpxHandle<BpxTpCoEdge> coEdge)
{
    // 句柄决定所有权：存储传入拥有句柄，线框存活期间保活该 CoEdge；
    // 借用句柄只登记引用，不参与计数。
    if (coEdge.IsNull())
    {
        throw std::invalid_argument(
            "BpxTpWire: coEdge cannot be null"
        );
    }

    m_CoEdges.push_back(std::move(coEdge));
}

void BpxTpWire::AddCoEdge(const BpxTpCoEdge& coEdge)
{
    // 借用：只登记引用，不转移所有权。
    AddCoEdge(BpxHandle<BpxTpCoEdge>(
        const_cast<BpxTpCoEdge*>(&coEdge), BpxBorrowTag::Borrow));
}

std::size_t BpxTpWire::CoEdgeCount() const noexcept
{
    return m_CoEdges.size();
}

const BpxTpCoEdge& BpxTpWire::GetCoEdge(std::size_t index) const
{
    return *m_CoEdges.at(index);
}

bool BpxTpWire::IsConnected() const noexcept
{
    if (m_CoEdges.empty())
    {
        return false;
    }

    for (std::size_t i = 0; i + 1 < m_CoEdges.size(); ++i)
    {
        const BpxTpVertex& currentEnd =
            m_CoEdges[i]->EndVertex();

        const BpxTpVertex& nextStart =
            m_CoEdges[i + 1]->StartVertex();

        if (&currentEnd != &nextStart)
        {
            return false;
        }
    }

    return true;
}

bool BpxTpWire::IsClosed() const noexcept
{
    if (!IsConnected())
    {
        return false;
    }

    const BpxTpVertex& firstStart =
        m_CoEdges.front()->StartVertex();

    const BpxTpVertex& lastEnd =
        m_CoEdges.back()->EndVertex();

    return &firstStart == &lastEnd;
}

void BpxTpWire::Reverse()
{
    // 路径反向 = 倒序 + 逐段翻转。只翻自身标记而不动 CoEdge 会让首尾脱节。
    std::reverse(m_CoEdges.begin(), m_CoEdges.end());

    for (BpxHandle<BpxTpCoEdge>& coEdge : m_CoEdges)
    {
        coEdge->Reverse();
    }

    BpxTpShape::Reverse();
}
}  // namespace BpxNsTopology

