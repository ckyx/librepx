#pragma once

#include "BpxTpEdge.h"
#include "BpxTpCoEdge.h"

#include <cstdint>
#include <stdexcept>
#include "BpxNs.h"

namespace BpxNsTopology
{

BpxTpCoEdge::BpxTpCoEdge(
    BpxId id,
    BpxHandle<BpxTpEdge> edge,
    BpxOrientation orientation,
    BpxGraphToken graphToken
):
BpxTpShape(BpxShapeType::CoEdge, id, orientation, graphToken),
m_Edge(std::move(edge))
{
    if (m_Edge.IsNull())
    {
        throw std::invalid_argument("BpxTpCoEdge: edge cannot be null");
    }

    if (id == 0)
    {
        throw std::invalid_argument(
            "BpxTpCoEdge ID cannot be zero"
        );
    }
}

BpxTpCoEdge::BpxTpCoEdge(
    BpxId id,
    BpxTpEdge& edge,
    BpxOrientation orientation,
    BpxGraphToken graphToken
):
BpxTpCoEdge(
    id,
    BpxHandle<BpxTpEdge>(&edge, BpxBorrowTag::Borrow),
    orientation,
    graphToken)
{
}

BpxTpCoEdge::BpxTpCoEdge(
    BpxId id,
    BpxHandle<BpxTpEdge> edge,
    BpxOrientation orientation,
    BpxHandle<BpxCurve2d> pCurve,
    BpxGraphToken graphToken
):
BpxTpShape(BpxShapeType::CoEdge, id, orientation, graphToken),
m_Edge(std::move(edge)),
m_PCurve(std::move(pCurve))
{
    if (m_Edge.IsNull())
    {
        throw std::invalid_argument("BpxTpCoEdge: edge cannot be null");
    }

    if (id == 0)
    {
        throw std::invalid_argument(
            "BpxTpCoEdge ID cannot be zero"
        );
    }
}

BpxId BpxTpCoEdge::Id() const noexcept
{
    return m_Id;
}

const BpxTpEdge& BpxTpCoEdge::GetEdge() const noexcept
{
    return *m_Edge;
}

const BpxTpVertex& BpxTpCoEdge::StartVertex() const noexcept
{
    if (m_Orientation == BpxOrientation::Forward)
    {
        return m_Edge->StartVertex();
    }

    return m_Edge->EndVertex();
}

const BpxTpVertex& BpxTpCoEdge::EndVertex() const noexcept
{
    if (m_Orientation == BpxOrientation::Forward)
    {
        return m_Edge->EndVertex();
    }

    return m_Edge->StartVertex();
}

bool BpxTpCoEdge::HasPCurve() const noexcept
{
    return !m_PCurve.IsNull();
}

const BpxCurve2d* BpxTpCoEdge::PCurve() const noexcept
{
    return m_PCurve.Get();
}
}  // namespace BpxNsTopology

