/**
 * @file BpxFacetRefiner.h
 * @brief 裁剪面细化与三角形键类
 *
 * 从 BpxMeshRefine.inc 迁入。TriKey 与 RefineTrimmedFacets 都是普通
 * const 成员函数；三角键复用 BpxMeshTopoKeys，向量运算复用 BpxMeshMath。
 */
#ifndef BPX_FACET_REFINER_H_INCLUDED
#define BPX_FACET_REFINER_H_INCLUDED

#include "BpxMeshFaceMesher.h"
#include "BpxMeshFaceMesherInternal.h"
#include "BpxMeshMath.h"
#include "BpxMeshTopologyOps.h"

#include <cstddef>
#include <cstdint>

class BpxSurface3d;
class BpxTpFace;

namespace bpx::mesh
{
class BpxFacetRefiner
{
public:
    BpxFacetRefiner() noexcept {}

    std::uint64_t TriKey(std::uint32_t a,
                         std::uint32_t b,
                         std::uint32_t c) const;

    bool RefineTrimmedFacets(const BpxSurface3d& surface,
                             const std::vector<detail::RingData>& rings,
                             const BpxTpFace& face,
                             detail::FaceData& data,
                             std::size_t triangleBegin,
                             const BpxFaceMeshOptions& options,
                             BpxMeshStatus& status) const;

private:
    BpxMeshTopologyOps m_TopologyOps;
    BpxMeshMath m_Math;
    BpxMeshTopoKeys m_Keys;

    const std::vector<detail::Point2d>& StructureUvOf(
        const detail::RingData& ring) const;
};
}  // namespace bpx::mesh

#endif  // BPX_FACET_REFINER_H_INCLUDED
