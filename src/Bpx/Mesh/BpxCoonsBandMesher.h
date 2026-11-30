/**
 * @file BpxCoonsBandMesher.h
 * @brief Coons 双线性带面网格类
 */
#ifndef BPX_COONS_BAND_MESHER_H_INCLUDED
#define BPX_COONS_BAND_MESHER_H_INCLUDED

#include "BpxMeshFaceMesher.h"
#include "BpxMeshFaceMesherInternal.h"
#include "BpxMeshMath.h"
#include "BpxMeshTopologyOps.h"
#include "BpxMeshUvGeometry.h"

class BpxSurface3d;
class BpxTpFace;

namespace bpx::mesh
{
class BpxCoonsBandMesher
{
public:
    BpxCoonsBandMesher() noexcept {}

    bool BuildCoonsBandMesh(const BpxTpFace& face,
                            const BpxSurface3d& surface,
                            const detail::RingData& outer,
                            detail::FaceData& data,
                            const BpxFaceMeshOptions& options,
                            BpxMeshStatus& status) const;

private:
    BpxMeshTopologyOps m_TopologyOps;
    BpxMeshMath m_Math;
    BpxMeshUvGeometry m_UvGeometry;
};
}  // namespace bpx::mesh

#endif  // BPX_COONS_BAND_MESHER_H_INCLUDED
