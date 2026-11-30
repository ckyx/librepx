/**
 * @file BpxHolePunchMesher.h
 * @brief 在已有底网格上挖孔：底网格铺满后按孔环挖空并收口
 */
#ifndef BPX_HOLE_PUNCH_MESHER_H_INCLUDED
#define BPX_HOLE_PUNCH_MESHER_H_INCLUDED

#include "BpxMeshFaceMesher.h"
#include "BpxMeshFaceMesherInternal.h"
#include "BpxMeshMath.h"
#include "BpxMeshTopologyOps.h"

class BpxSurface3d;
class BpxTpFace;

namespace bpx::mesh
{
class BpxHolePunchMesher
{
public:
    BpxHolePunchMesher() noexcept {}

    bool PunchHolesIntoGridMesh(const BpxTpFace& face,
                                const BpxSurface3d& surface,
                                const detail::RingData& outer,
                                const std::vector<detail::RingData>& holes,
                                std::size_t triMark,
                                detail::FaceData& data) const;

private:
    BpxMeshTopologyOps m_TopologyOps;
    BpxMeshMath m_Math;
};
}  // namespace bpx::mesh

#endif  // BPX_HOLE_PUNCH_MESHER_H_INCLUDED
