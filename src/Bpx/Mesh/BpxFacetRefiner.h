/**
 * @file BpxFacetRefiner.h
 * @brief 裁剪面细化与三角形键类
 *
 * 从 BpxMeshRefine.inc 迁入。TriKey 与 RefineTrimmedFacets 都是普通
 * const 成员函数；三角键复用 BpxMeshTopoKeys，向量运算复用 BpxMeshMath。
 */
#ifndef BPX_FACET_REFINER_H_INCLUDED
#define BPX_FACET_REFINER_H_INCLUDED

#include "BpxFaceMesher.h"
#include "BpxMesh.h"
#include "BpxMeshDomain.h"
#include "BpxTopologyOps.h"

#include <cstddef>
#include <cstdint>
#include "BpxNs.h"

namespace BpxNsGeometry { class BpxSurface3d; }
namespace BpxNsTopology { class BpxTpFace; }
namespace BpxNsMesh
{

class BpxFacetRefiner
{
public:
    BpxFacetRefiner() noexcept {}

    std::uint64_t TriKey(std::uint32_t a,
                         std::uint32_t b,
                         std::uint32_t c) const;

    bool RefineTrimmedFacets(const BpxSurface3d& surface,
                             const std::vector<BpxNsMeshDetail::RingData>& rings,
                             const BpxTpFace& face,
                             BpxNsMeshDetail::FaceData& data,
                             std::size_t triangleBegin,
                             const BpxMeshOptions& options,
                             BpxMeshStatus& status) const;

private:
    BpxTopologyOps m_TopologyOps;
    BpxMeshMath m_Math;
    BpxMeshTopoKeys m_Keys;
};

}  // namespace BpxNsMesh
#endif  // BPX_FACET_REFINER_H_INCLUDED
