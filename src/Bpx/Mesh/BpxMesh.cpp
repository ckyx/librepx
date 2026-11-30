#include "BpxMesh.h"

void BpxMesh::AssignNodes(const std::vector<BpxPoint3d>& points)
{
    m_Nodes.clear();
    m_Nodes.reserve(points.size());

    for (const BpxPoint3d& point : points)
    {
        m_Nodes.push_back(BpxMeshNode(point));
    }
}

void BpxMesh::AssignNodes(std::initializer_list<BpxPoint3d> points)
{
    m_Nodes.clear();
    m_Nodes.reserve(points.size());

    for (const BpxPoint3d& point : points)
    {
        m_Nodes.push_back(BpxMeshNode(point));
    }
}

void BpxMesh::Clear() noexcept
{
    m_Nodes.clear();
    m_Triangles.clear();
    m_Normals.clear();
    m_CornerNormals.clear();
    m_Boundary.clear();
    m_Status = BpxMeshStatus::Empty;
}
