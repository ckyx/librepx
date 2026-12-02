/**
 * @file  BpxTpVertex.cpp
 * @brief BpxTpVertex 的实现
 */
#include "BpxTpVertex.h"

#include "BpxVector3d.h"

#include <cmath>
#include "BpxNs.h"

namespace BpxNsTopology
{

BpxTpVertex::BpxTpVertex(
    const BpxPoint3d& point,
    BpxGraphToken graphToken,
    BpxTolerance tolerance) :
    BpxTpShape(
        BpxShapeType::Vertex,
        0,
        BpxOrientation::Forward,
        graphToken,
        tolerance),  // Id 0：尚未被拓扑模型收录
    m_Point(point)
{
}

BpxTpVertex::BpxTpVertex(
    BpxId id,
    const BpxPoint3d& point,
    BpxGraphToken graphToken,
    BpxTolerance tolerance) :
    BpxTpShape(
        BpxShapeType::Vertex,
        id,
        BpxOrientation::Forward,
        graphToken,
        tolerance),
    m_Point(point)
{
}

BpxTpVertex::~BpxTpVertex()
{
}

BpxPoint3d BpxTpVertex::Point() const
{
    // 返回值拷贝（非引用）：调用方拿到的是快照，不可能意外改写拓扑数据。
    return m_Point;
}

BpxId BpxTpVertex::Id() const noexcept
{
    // 只读标识：拓扑模型用它做索引键，因此不允许在顶点生命周期内改变。
    return m_Id;
}

void BpxTpVertex::Reverse()
{
    // 0 维实体没有方向：保持 Forward，不做任何翻转。
}

bool BpxTpVertex::IsCoincident(
    const BpxTpVertex& other,
    double tolerance) const noexcept
{
    const BpxVector3d delta(
        other.m_Point.X() - m_Point.X(),
        other.m_Point.Y() - m_Point.Y(),
        other.m_Point.Z() - m_Point.Z());
    const double distance = delta.Length();

    if (!std::isfinite(distance))
        return false;

    return tolerance > 0.0 ? distance <= tolerance : distance == 0.0;
}
}  // namespace BpxNsTopology

