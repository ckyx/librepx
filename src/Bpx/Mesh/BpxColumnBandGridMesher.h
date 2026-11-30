/**
 * @file BpxColumnBandGridMesher.h
 * @brief 列式带面结构网格类
 */
#ifndef BPX_COLUMN_BAND_GRID_MESHER_H_INCLUDED
#define BPX_COLUMN_BAND_GRID_MESHER_H_INCLUDED

#include "BpxHolePunchMesher.h"
#include "BpxMeshFaceMesher.h"
#include "BpxMeshFaceMesherInternal.h"
#include "BpxMeshMath.h"
#include "BpxMeshTopologyOps.h"

#include <cstddef>

class BpxSurface3d;
class BpxTpFace;

namespace bpx::mesh
{
class BpxColumnBandGridMesher
{
public:
    BpxColumnBandGridMesher() noexcept {}

    bool BuildColumnBandGridMesh(const BpxTpFace& face,
                                 const BpxSurface3d& surface,
                                 const detail::RingData& outer,
                                 const std::vector<detail::RingData>& holes,
                                 detail::FaceData& data,
                                 const BpxFaceMeshOptions& options,
                                 BpxMeshStatus& status) const;

private:
    BpxMeshTopologyOps m_TopologyOps;
    BpxMeshMath m_Math;
    BpxHolePunchMesher m_HolePunchMesher;

    bool ColumnBandGridAttempt(const BpxTpFace& face,
                               const BpxSurface3d& surface,
                               const detail::RingData& outer,
                               const std::vector<detail::RingData>& holes,
                               bool swap,
                               std::size_t nodeMark,
                               std::size_t triMark,
                               std::size_t uvMark,
                               detail::FaceData& data,
                               const BpxFaceMeshOptions& options,
                               BpxMeshStatus& status) const;
};
}  // namespace bpx::mesh

#endif  // BPX_COLUMN_BAND_GRID_MESHER_H_INCLUDED
