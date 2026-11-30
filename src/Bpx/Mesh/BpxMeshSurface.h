/**
 * @file BpxMeshSurface.h
 * @brief 非平面/非圆柱曲面的通用参数网格 fallback
 */
#ifndef BPX_MESH_SURFACE_H_INCLUDED
#define BPX_MESH_SURFACE_H_INCLUDED

#include "BpxIncrementalMesh.h"

namespace bpx::mesh::detail
{
/// 在 ParameterDomain 上均匀采样；不做线框裁剪，成功时 Status=UntrimmedFallback
bool BuildParametricFallback(
    const BpxTpFace& face,
    double linearDeflection,
    BpxFaceMesh& mesh
);
}  // namespace bpx::mesh::detail

#endif  // BPX_MESH_SURFACE_H_INCLUDED
