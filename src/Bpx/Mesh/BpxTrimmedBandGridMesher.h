/**
 * @file BpxTrimmedBandGridMesher.h
 * @brief 裁剪带面分区结构网格生成类
 *
 * 从 BpxMeshTrimmedBandGrid.inc 迁入。算法主体是本类的普通 const 成员函数，
 * 曲面能力判定、几何度量、UV 几何、拓扑修整与三角化检查复用已有类。
 */
#ifndef BPX_TRIMMED_BAND_GRID_MESHER_H_INCLUDED
#define BPX_TRIMMED_BAND_GRID_MESHER_H_INCLUDED

#include "BpxMeshFaceMesher.h"
#include "BpxMeshFaceMesherInternal.h"
#include "BpxMeshMath.h"
#include "BpxMeshTopologyOps.h"
#include "BpxMeshTriangulationOps.h"
#include "BpxMeshUvGeometry.h"
#include "BpxSurfaceTraitsAnalyzer.h"

class BpxSurface3d;
class BpxTpFace;

namespace bpx::mesh
{
class BpxTrimmedBandGridMesher
{
public:
    BpxTrimmedBandGridMesher() noexcept {}

    bool BuildTrimmedBandGrid(const BpxTpFace& face,
                              const BpxSurface3d& surface,
                              const detail::RingData& outer,
                              const std::vector<detail::RingData>& holes,
                              detail::FaceData& data,
                              const BpxFaceMeshOptions& options,
                              BpxMeshStatus& status) const;

private:
    BpxMeshTopologyOps m_TopologyOps;
    BpxMeshTriangulationOps m_TriangulationOps;
    BpxMeshMath m_Math;
    BpxMeshGeometry m_Geometry;
    BpxMeshUvGeometry m_UvGeometry;
    BpxSurfaceTraitsAnalyzer m_SurfaceTraits;
};
}  // namespace bpx::mesh

#endif  // BPX_TRIMMED_BAND_GRID_MESHER_H_INCLUDED
