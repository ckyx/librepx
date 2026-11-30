/**
 * @file BpxAnnulusStitchMesher.h
 * @brief 单孔环带缝合网格类
 */
#ifndef BPX_ANNULUS_STITCH_MESHER_H_INCLUDED
#define BPX_ANNULUS_STITCH_MESHER_H_INCLUDED

#include "BpxMeshFaceMesher.h"
#include "BpxMeshFaceMesherInternal.h"
#include "BpxMeshMath.h"
#include "BpxMeshTopologyOps.h"

class BpxSurface3d;
class BpxTpFace;

namespace bpx::mesh
{
class BpxAnnulusStitchMesher
{
public:
    BpxAnnulusStitchMesher() noexcept {}

    bool BuildAnnulusStitchMesh(const BpxTpFace& face,
                                const BpxSurface3d& surface,
                                const detail::RingData& outer,
                                const std::vector<detail::RingData>& holes,
                                detail::FaceData& data,
                                const BpxFaceMeshOptions& options,
                                BpxMeshStatus& status) const;

private:
    BpxMeshTopologyOps m_TopologyOps;
    BpxMeshMath m_Math;
};
}  // namespace bpx::mesh

#endif  // BPX_ANNULUS_STITCH_MESHER_H_INCLUDED
