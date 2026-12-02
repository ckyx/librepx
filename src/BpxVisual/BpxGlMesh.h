/**
 * @file    BpxGlMesh.h
 * @brief   渲染层三角汤（CPU 侧顶点数据），由 `BpxMeshToGl` 从 `BpxMesh` 转换而来
 * @ingroup GLViewer
 *
 * @details
 *   分工：
 *   `BpxIncrementalMesh`（Mesh 层，三角化 + 合并焊接）→ `BpxMesh` →
 *   `BpxMeshToGl`（本类的唯一生产者）→ `BpxGlMesh`（GL 可直接 DrawArrays 的三角汤）。
 *
 *   本类是纯数据 + 少量统计/合并操作，不认识 BREP，也不驱动三角化：
 *   - 每 3 个 float 一个顶点，每 3 个顶点一个三角形（三角汤，无索引）；
 *   - 法向逐顶点，与位置一一对应；
 *   - 包围盒用于相机取景。
 *
 *   顶点缓冲私有，只有 `BpxMeshToGl` 能写（友元），其他读者一律经访问器取只读视图。
 *
 * @par 单位
 *   沿用库内约定，全部为毫米。
 */
#ifndef BPX_GLVIEWER_GL_MESH_H_INCLUDED
#define BPX_GLVIEWER_GL_MESH_H_INCLUDED

#include "BpxMat4.h"

#include <cstddef>
#include <vector>
#include "BpxNs.h"

namespace BpxNsVisual
{

class BpxMeshToGl;

class BpxGlMesh final
{
public:
    BpxGlMesh() = default;

    /// 每 3 个 float 一个顶点，每 3 个顶点一个三角形
    const std::vector<float>& Positions() const noexcept { return m_Positions; }

    /// 与位置一一对应的逐顶点法向
    const std::vector<float>& Normals() const noexcept { return m_Normals; }

    /// 包围盒下角
    BpxVec3f Min() const noexcept { return m_Min; }

    /// 包围盒上角
    BpxVec3f Max() const noexcept { return m_Max; }

    /// 是否至少生成了一个三角形
    bool HasGeometry() const noexcept { return m_HasGeometry; }

    /// 顶点数，即 `Positions()` 的三元组个数
    std::size_t VertexCount() const noexcept;

    /// 三角形数，恰为 VertexCount() / 3
    std::size_t TriangleCount() const noexcept;

    /// 包围盒中心
    BpxVec3f Center() const noexcept;

    /// 包围盒外接球半径，用于相机取景；无几何时返回 1.0
    float Radius() const noexcept;

    /**
     * @brief 并入另一张三角汤（Compound 逐子形状合并时用）
     * @param other 另一张网格，函数只读
     * @note  位置与法向按三角形顺序追加，包围盒取并集；`other` 无几何时不做任何事
     */
    void Append(const BpxGlMesh& other);

    /// 清空顶点/法向/包围盒并回到“无几何”
    void Clear() noexcept;

private:
    friend class BpxMeshToGl;

    std::vector<float> m_Positions;
    std::vector<float> m_Normals;
    BpxVec3f m_Min = BpxVec3f(0.0f, 0.0f, 0.0f);
    BpxVec3f m_Max = BpxVec3f(0.0f, 0.0f, 0.0f);
    bool m_HasGeometry = false;
};

}  // namespace BpxNsVisual
#endif // BPX_GLVIEWER_GL_MESH_H_INCLUDED
