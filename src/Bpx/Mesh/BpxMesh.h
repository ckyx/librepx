/**
 * @file BpxMesh.h
 * @brief Mesh 层的带索引网格容器：节点 / 三角形 / 节点法向 / 逐角法向 / 边界
 *
 * @details
 *   - 一个 BpxMesh 只描述一张面（或拼接后的整件）网格，节点下标是局部的；
 *   - `Boundary()` 由最终三角形统计得到（只被一个三角形使用的边）；
 *   - 平面/参数曲面路径都写逐节点解析法向；整件焊接合并写逐角法向，
 *     保证折角两侧不被平均到同一个顶点法向上。
 */
#ifndef BPX_MESH_H_INCLUDED
#define BPX_MESH_H_INCLUDED

#include "BpxMeshEdge.h"
#include "BpxMeshNode.h"
#include "BpxMeshNormal.h"
#include "BpxMeshStatus.h"
#include "BpxMeshTriangle.h"

#include <cstddef>
#include <initializer_list>
#include <vector>

class BpxMesh
{
public:
    BpxMesh() = default;

    std::vector<BpxMeshNode>& Nodes() noexcept { return m_Nodes; }
    const std::vector<BpxMeshNode>& Nodes() const noexcept { return m_Nodes; }

    std::vector<BpxMeshTriangle>& Triangles() noexcept { return m_Triangles; }
    const std::vector<BpxMeshTriangle>& Triangles() const noexcept
    {
        return m_Triangles;
    }

    std::vector<BpxMeshNormal>& Normals() noexcept { return m_Normals; }
    const std::vector<BpxMeshNormal>& Normals() const noexcept
    {
        return m_Normals;
    }

    std::vector<BpxMeshNormal>& CornerNormals() noexcept
    {
        return m_CornerNormals;
    }
    const std::vector<BpxMeshNormal>& CornerNormals() const noexcept
    {
        return m_CornerNormals;
    }

    std::vector<BpxMeshEdge>& Boundary() noexcept { return m_Boundary; }
    const std::vector<BpxMeshEdge>& Boundary() const noexcept
    {
        return m_Boundary;
    }

    BpxMeshStatus Status() const noexcept { return m_Status; }
    BpxMeshStatus& Status() noexcept { return m_Status; }
    void SetStatus(BpxMeshStatus status) noexcept { m_Status = status; }

    std::size_t NodeCount() const noexcept { return m_Nodes.size(); }
    std::size_t TriangleCount() const noexcept { return m_Triangles.size(); }
    bool IsEmpty() const noexcept { return m_Triangles.empty(); }

    /// 逐节点法向是否完整可用
    bool HasNodeNormals() const noexcept
    {
        return !m_Normals.empty() && m_Normals.size() == m_Nodes.size();
    }

    /// 逐角法向是否完整可用（长度 = 3 × 三角形数）
    bool HasCornerNormals() const noexcept
    {
        return !m_CornerNormals.empty() &&
               m_CornerNormals.size() == m_Triangles.size() * 3u;
    }

    /// 由点列写入节点；容器内容整体替换
    void AssignNodes(const std::vector<BpxPoint3d>& points);
    void AssignNodes(std::initializer_list<BpxPoint3d> points);

    /// 清空全部数组并回到 Empty
    void Clear() noexcept;

private:
    std::vector<BpxMeshNode> m_Nodes;
    std::vector<BpxMeshTriangle> m_Triangles;
    std::vector<BpxMeshNormal> m_Normals;
    std::vector<BpxMeshNormal> m_CornerNormals;
    std::vector<BpxMeshEdge> m_Boundary;
    BpxMeshStatus m_Status = BpxMeshStatus::Empty;
};

#endif  // BPX_MESH_H_INCLUDED
