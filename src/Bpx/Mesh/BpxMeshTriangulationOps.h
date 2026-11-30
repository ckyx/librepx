/**
 * @file BpxMeshTriangulationOps.h
 * @brief 面网格三角化、条带拼接与拓扑检查类
 *
 * 从 BpxMeshFaceMesher.cpp 的文本包含片段迁入。所有算法均为该类的普通
 * const 成员函数；统一的边键与向量运算复用 BpxMeshTopoKeys / BpxMeshMath。
 */
#ifndef BPX_MESH_TRIANGULATION_OPS_H_INCLUDED
#define BPX_MESH_TRIANGULATION_OPS_H_INCLUDED

#include "BpxMeshFaceMesher.h"
#include "BpxMeshFaceMesherInternal.h"
#include "BpxMeshMath.h"
#include "BpxMeshTopologyOps.h"

#include <cstddef>
#include <cstdint>
#include <vector>

class BpxSurface3d;
class BpxTpFace;

namespace bpx::mesh
{
class BpxMeshTriangulationOps
{
public:
    BpxMeshTriangulationOps() noexcept {}

    void UnifyTriangleOrientation(BpxMesh& mesh) const;

    bool TriangulateTrimmed(const BpxSurface3d& surface,
                            const BpxTpFace& face,
                            const detail::RingData& outer,
                            const std::vector<detail::RingData>& holes,
                            detail::FaceData& data,
                            double linearDeflection,
                            BpxMeshStatus& status) const;

    bool CoversRingNodes(const std::vector<const detail::RingData*>& rings,
                         const BpxMesh& mesh,
                         std::size_t triangleBegin) const;

    bool BandTopologyClean(const BpxMesh& mesh,
                           std::size_t triangleBegin) const;

    bool TriangulateBand(const BpxTpFace& face,
                         const std::vector<detail::Point2d>& railLow,
                         const std::vector<detail::Point2d>& railHigh,
                         const std::vector<detail::Point2d>& seamLeft,
                         const std::vector<detail::Point2d>& seamRight,
                         bool wrap,
                         detail::FaceData& data) const;

private:
    BpxMeshTopologyOps m_TopologyOps;
    BpxMeshMath m_Math;
    BpxMeshTopoKeys m_Keys;

    void FlipTriangle(BpxMeshTriangle& triangle) const;
    bool Traverses(const BpxMeshTriangle& triangle,
                   std::uint32_t from,
                   std::uint32_t to) const;
    bool StraightSeam(const BpxMesh& mesh,
                      const std::vector<detail::Point2d>& seam,
                      const detail::Point2d& a,
                      const detail::Point2d& b) const;
};
}  // namespace bpx::mesh

#endif  // BPX_MESH_TRIANGULATION_OPS_H_INCLUDED
