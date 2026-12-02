/**
 * @file    BpxGlMesh.cpp
 * @brief   `BpxGlMesh` 的统计、合并与清空
 */
#include "BpxGlMesh.h"

#include <algorithm>
#include <cmath>
#include "BpxNs.h"

namespace BpxNsVisual
{

std::size_t BpxGlMesh::VertexCount() const noexcept
{
    return m_Positions.size() / 3;
}

std::size_t BpxGlMesh::TriangleCount() const noexcept
{
    return VertexCount() / 3;
}

BpxVec3f BpxGlMesh::Center() const noexcept
{
    return BpxVec3f((m_Min.X + m_Max.X) * 0.5f,
                    (m_Min.Y + m_Max.Y) * 0.5f,
                    (m_Min.Z + m_Max.Z) * 0.5f);
}

float BpxGlMesh::Radius() const noexcept
{
    if (!m_HasGeometry)
        return 1.0f;

    // 包围盒对角线的一半，与线框的取景口径一致
    const BpxVec3f diagonal = m_Max - m_Min;

    return 0.5f * static_cast<float>(std::sqrt(BpxDot(diagonal, diagonal)));
}

void BpxGlMesh::Append(const BpxGlMesh& other)
{
    if (!other.m_HasGeometry)
        return;

    m_Positions.insert(m_Positions.end(), other.m_Positions.begin(), other.m_Positions.end());
    m_Normals.insert(m_Normals.end(), other.m_Normals.begin(), other.m_Normals.end());

    if (!m_HasGeometry)
    {
        m_Min = other.m_Min;
        m_Max = other.m_Max;
        m_HasGeometry = true;
        return;
    }

    m_Min.X = std::min(m_Min.X, other.m_Min.X);
    m_Min.Y = std::min(m_Min.Y, other.m_Min.Y);
    m_Min.Z = std::min(m_Min.Z, other.m_Min.Z);

    m_Max.X = std::max(m_Max.X, other.m_Max.X);
    m_Max.Y = std::max(m_Max.Y, other.m_Max.Y);
    m_Max.Z = std::max(m_Max.Z, other.m_Max.Z);
}

void BpxGlMesh::Clear() noexcept
{
    m_Positions.clear();
    m_Normals.clear();
    m_Min = BpxVec3f(0.0f, 0.0f, 0.0f);
    m_Max = BpxVec3f(0.0f, 0.0f, 0.0f);
    m_HasGeometry = false;
}
}  // namespace BpxNsVisual

