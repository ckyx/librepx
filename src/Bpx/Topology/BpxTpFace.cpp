
#include "BpxTpFace.h"

#include <stdexcept>
#include <utility>
#include "BpxNs.h"

namespace BpxNsTopology
{

BpxTpFace::BpxTpFace(
    BpxId id,
    BpxHandle<BpxSurface3d> surface,
    BpxHandle<BpxTpWire> outerWire,
    FaceOrientation orientation,
    BpxGraphToken graphToken
)
    : BpxTpShape(BpxShapeType::Face, id, orientation, graphToken),
        m_Surface(std::move(surface)),
        m_OuterWire(std::move(outerWire))
{
    if (m_Id == 0)
    {
        throw std::invalid_argument(
            "Face ID cannot be zero"
        );
    }

    if (m_Surface.IsNull())
    {
        throw std::invalid_argument(
            "Face surface cannot be null"
        );
    }

    if (m_OuterWire.IsNull())
    {
        throw std::invalid_argument(
            "Face outer wire cannot be null"
        );
    }

    if (!m_OuterWire->IsClosed())
    {
        throw std::invalid_argument(
            "Face outer wire must be closed"
        );
    }
}

BpxTpFace::BpxTpFace(
    BpxId id,
    const BpxSurface3d& surface,
    const BpxTpWire& outerWire,
    FaceOrientation orientation,
    BpxGraphToken graphToken
)
    : BpxTpFace(
        id,
        BpxHandle<BpxSurface3d>(
            const_cast<BpxSurface3d*>(&surface), BpxBorrowTag::Borrow),
        BpxHandle<BpxTpWire>(
            const_cast<BpxTpWire*>(&outerWire), BpxBorrowTag::Borrow),
        orientation,
        graphToken)
{
}

BpxId BpxTpFace::Id() const noexcept
{
    return m_Id;
}

const BpxSurface3d& BpxTpFace::Surface() const noexcept
{
    return *m_Surface;
}

const BpxTpWire& BpxTpFace::OuterWire() const noexcept
{
    return *m_OuterWire;
}

void BpxTpFace::AddInnerWire(BpxHandle<BpxTpWire> innerWire)
{
    // 句柄决定所有权：存储传入拥有句柄；借用句柄只登记引用。
    if (innerWire.IsNull())
    {
        throw std::invalid_argument(
            "Face inner wire cannot be null"
        );
    }

    if (!innerWire->IsClosed())
    {
        throw std::invalid_argument(
            "Face inner wire must be closed"
        );
    }

    m_InnerWires.push_back(std::move(innerWire));
}

void BpxTpFace::AddInnerWire(const BpxTpWire& innerWire)
{
    // 借用：内环属于上层存储，面不复制也不销毁它。
    AddInnerWire(BpxHandle<BpxTpWire>(
        const_cast<BpxTpWire*>(&innerWire), BpxBorrowTag::Borrow));
}

std::size_t BpxTpFace::InnerWireCount() const noexcept
{
    return m_InnerWires.size();
}

const BpxTpWire& BpxTpFace::GetInnerWire(std::size_t index) const
{
    return *m_InnerWires.at(index);
}

bool BpxTpFace::HasPCurves() const noexcept
{
    const auto allHavePCurve = [](const BpxTpWire& wire) noexcept
    {
        for (std::size_t i = 0; i < wire.CoEdgeCount(); ++i)
        {
            if (!wire.GetCoEdge(i).HasPCurve())
                return false;
        }
        return true;
    };

    if (!m_OuterWire.IsNull() && !allHavePCurve(*m_OuterWire))
        return false;

    for (const BpxHandle<BpxTpWire>& inner : m_InnerWires)
    {
        if (!inner.IsNull() && !allHavePCurve(*inner))
            return false;
    }
    return true;
}

BpxVector3d BpxTpFace::Normal(
    double u,
    double v
) const
{
    BpxVector3d normal = m_Surface->Normal(u, v);

    if (m_Orientation == BpxOrientation::Reversed)
    {
        return -normal;
    }

    return normal;
}

void BpxTpFace::Reverse()
{
    // 曲面与外边界都不动，只有朝向翻转；Normal() 依据方向标记自动取反。
    BpxTpShape::Reverse();
}
}  // namespace BpxNsTopology

