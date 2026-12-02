/**
 * @file  BpxTpShape.cpp
 * @brief BpxTpShape 的实现（身份/方向/等价判定）
 */
#include "BpxTpShape.h"
#include "BpxNs.h"

namespace BpxNsTopology
{

BpxTpShape::BpxTpShape(BpxShapeType type,
                   BpxId id,
                   BpxOrientation orientation,
                   BpxGraphToken graphToken,
                   BpxTolerance tolerance) noexcept :
    m_Id(id),
    m_Orientation(orientation),
    m_GraphToken(graphToken),
    m_TpId(BpxMakeTpId()),
    m_Tolerance(tolerance),
    m_Type(type)
{
}

bool BpxTpShape::IsNull() const noexcept
{
    return m_Type == BpxShapeType::Null || m_Id == 0;
}

BpxShapeType BpxTpShape::ShapeType() const noexcept
{
    return m_Type;
}

BpxOrientation BpxTpShape::Orientation() const noexcept
{
    return m_Orientation;
}

void BpxTpShape::Reverse()
{
    // 只有两个取值，翻转等价于「取反」。
    m_Orientation = (m_Orientation == BpxOrientation::Forward)
                        ? BpxOrientation::Reversed
                        : BpxOrientation::Forward;
}

bool BpxTpShape::IsSame(const BpxTpShape& other) const noexcept
{
    // 全局 BpxTpId 是唯一身份；空形状不承载身份。
    if (IsNull() || other.IsNull())
    {
        return false;
    }
    return m_TpId == other.m_TpId;
}

bool BpxTpShape::IsEqual(const BpxTpShape& other) const noexcept
{
    return IsSame(other) && m_Orientation == other.m_Orientation;
}
}  // namespace BpxNsTopology

