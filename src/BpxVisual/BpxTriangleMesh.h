/**
 * @file BpxTriangleMesh.h
 * @brief   一帧实心渲染用的 CPU 侧三角汤（Positions + Normals + 包围盒）
 * @ingroup GLViewer
 *
 * @details
 *   把几何离散成 GL 可直接 DrawArrays(GL_TRIANGLES) 的三角汤：每 3 个 float
 *   一个顶点坐标，每 3 个顶点一个三角形；法向与顶点一一对应，逐顶点给出。
 *
 *   独立的头文件是为了让三角化的生产者（`BpxIncrementalMesh`，显示与 STL
 *   共用）与打包者（`BpxMeshBuilder`）共用同一份数据结构，而不必互相包含
 *   头文件。
 *
 * @par 单位
 *   沿用库内约定，全部为毫米。
 */
#ifndef BPX_GLVIEWER_TRIANGLE_MESH_H_INCLUDED
#define BPX_GLVIEWER_TRIANGLE_MESH_H_INCLUDED

#include "BpxMat4.h"

#include <cstddef>
#include <vector>
#include "BpxNs.h"

namespace BpxNsVisual
{

/// 一帧实心渲染需要的 CPU 侧数据：三角汤 + 逐顶点法向
struct BpxTriangleMesh
{
    std::vector<float> Positions;   ///< 每 3 个 float 一个顶点，每 3 个顶点一个三角形
    std::vector<float> Normals;     ///< 与 Positions 一一对应的逐顶点法向
    BpxVec3f Min;                   ///< 包围盒下角
    BpxVec3f Max;                   ///< 包围盒上角
    bool HasGeometry = false;       ///< 是否至少生成了一个三角形

    /// 顶点数，即 Positions 的三元组个数
    std::size_t VertexCount() const noexcept;

    /// 三角形数，恰为 VertexCount() / 3
    std::size_t TriangleCount() const noexcept;

    /// 包围盒中心
    BpxVec3f Center() const noexcept;

    /// 包围盒外接球半径，用于相机取景；无几何时返回 1.0
    float Radius() const noexcept;
};

}  // namespace BpxNsVisual
#endif  // BPX_GLVIEWER_TRIANGLE_MESH_H_INCLUDED
