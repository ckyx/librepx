/**
 * @file BpxTriangleMesh.cpp
 * @brief   三角汤的访问器实现
 */
#include "BpxTriangleMesh.h"

#include <cmath>
#include "BpxNs.h"

namespace BpxNsVisual
{

std::size_t BpxTriangleMesh::VertexCount() const noexcept
{
    return Positions.size() / 3;
}

std::size_t BpxTriangleMesh::TriangleCount() const noexcept
{
    return VertexCount() / 3;
}

BpxVec3f BpxTriangleMesh::Center() const noexcept
{
    return BpxVec3f((Min.X + Max.X) * 0.5f,
                    (Min.Y + Max.Y) * 0.5f,
                    (Min.Z + Max.Z) * 0.5f);
}

float BpxTriangleMesh::Radius() const noexcept
{
    if (!HasGeometry)
    {
        return 1.0f;
    }

    // 包围盒对角线的一半，与线框的取景口径一致
    const BpxVec3f diagonal = Max - Min;

    return 0.5f * std::sqrt(BpxDot(diagonal, diagonal));
}
}  // namespace BpxNsVisual

