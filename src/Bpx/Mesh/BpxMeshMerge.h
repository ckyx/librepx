/**
 * @file BpxMeshMerge.h
 * @brief 多张面网格的拼接（纯追加）与焊接合并（位置全局共享 + 逐角法向）
 */
#ifndef BPX_MESH_MERGE_H_INCLUDED
#define BPX_MESH_MERGE_H_INCLUDED

#include "BpxMesh.h"

#include <vector>

namespace bpx::mesh
{
/**
 * @brief 纯拼接：节点、三角形、法向依次追加，下标整体平移
 * @note  不做任何按距离的顶点吸附；接缝闭合由共享边采样保证
 */
BpxMesh MergeFaceMeshes(const std::vector<const BpxMesh*>& faces);

/**
 * @brief 焊接合并：按位置把重复节点并到同一全局下标
 * @param snap 位置判同容差（mm）
 * @note  折角两侧法向不同，因此法向随三角形逐角保存到 CornerNormals()
 */
BpxMesh MergeFaceMeshesWelded(const std::vector<const BpxMesh*>& faces,
                              double snap);
}  // namespace bpx::mesh

#endif  // BPX_MESH_MERGE_H_INCLUDED
