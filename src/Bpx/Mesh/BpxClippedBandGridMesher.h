/**
 * @file BpxClippedBandGridMesher.h
 * @brief 裁剪带面结构网格生成类
 *
 * 从 BpxMeshClippedBandGrid.inc 迁入。算法主体是本类的普通 const 成员函数，
 * 拓扑修整、三角化检查、UV 几何和基础数学复用已有类。
 */
#ifndef BPX_CLIPPED_BAND_GRID_MESHER_H_INCLUDED
#define BPX_CLIPPED_BAND_GRID_MESHER_H_INCLUDED

#include "BpxMeshFaceMesher.h"
#include "BpxMeshFaceMesherInternal.h"
#include "BpxMeshMath.h"
#include "BpxMeshTopologyOps.h"
#include "BpxMeshTriangulationOps.h"

class BpxSurface3d;
class BpxTpFace;

namespace bpx::mesh
{
class BpxClippedBandGridMesher
{
public:
    BpxClippedBandGridMesher() noexcept {}

    bool BuildClippedBandGrid(const BpxTpFace& face,
                              const BpxSurface3d& surface,
                              const detail::RingData& outer,
                              detail::FaceData& data,
                              const BpxFaceMeshOptions& options,
                              BpxMeshStatus& status) const;

private:
    BpxMeshTopologyOps m_TopologyOps;
    BpxMeshTriangulationOps m_TriangulationOps;
    BpxMeshMath m_Math;
};
}  // namespace bpx::mesh

#endif  // BPX_CLIPPED_BAND_GRID_MESHER_H_INCLUDED
