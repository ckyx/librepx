/**
 * @file BpxFaceMeshFinalizer.h
 * @brief 单面网格采纳门禁与收尾类
 *
 * 从 BpxMeshDispatch.inc 尾部迁入。统一验收、失败重铺、法向/边界收尾与
 * 诊断转储已移除；细化、三角化、兜底与拓扑修整复用已有类。
 */
#ifndef BPX_FACE_MESH_FINALIZER_H_INCLUDED
#define BPX_FACE_MESH_FINALIZER_H_INCLUDED

#include "BpxFacetRefiner.h"
#include "BpxFallbackMesher.h"
#include "BpxMeshFaceMesher.h"
#include "BpxMeshFaceMesherInternal.h"
#include "BpxMeshRobust.h"
#include "BpxMeshTopologyOps.h"
#include "BpxMeshTriangulationOps.h"

#include <cstddef>
#include <vector>

class BpxSurface3d;

namespace bpx::mesh
{
class BpxFaceMeshFinalizer
{
public:
    BpxMesh Finalize(const BpxTpFace& face,
                     const BpxSurface3d& surface,
                     const BpxFaceMeshOptions& options,
                     const std::vector<detail::RingData>& rings,
                     detail::FaceData& data,
                     const char*& usedPath,
                     BpxMeshStatus& status);

private:
    BpxMeshTopologyOps m_TopologyOps;
    BpxMeshTriangulationOps m_TriangulationOps;
    BpxFacetRefiner m_FacetRefiner;
    BpxFallbackMesher m_FallbackMesher;

    BpxMeshAcceptance Reaccept(
        const BpxSurface3d& surface,
        const BpxFaceMeshOptions& options,
        const std::vector<std::vector<BpxPoint3d>>& ringPoints,
        const detail::FaceData& data) const;
    void ResetToRingNodes(const std::vector<detail::RingData>& rings,
                          detail::FaceData& data) const;
};
}  // namespace bpx::mesh

#endif  // BPX_FACE_MESH_FINALIZER_H_INCLUDED
