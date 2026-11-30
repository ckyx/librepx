/**
 * @file BpxPatchGridMesher.h
 * @brief 参数域四边域结构化网格生成类
 *
 * 从 BpxMeshFaceMesher.cpp 的文本包含片段迁入。边界链切分、角点识别和
 * Coons 混合都作为本类的普通 const 成员函数实现；三角化、拓扑修整和
 * 基础数学分别复用已有类，不重复实现。
 */
#ifndef BPX_PATCH_GRID_MESHER_H_INCLUDED
#define BPX_PATCH_GRID_MESHER_H_INCLUDED

#include "BpxMeshFaceMesher.h"
#include "BpxMeshFaceMesherInternal.h"
#include "BpxMeshMath.h"
#include "BpxMeshTopologyOps.h"
#include "BpxMeshTriangulationOps.h"
#include "BpxMeshUvGeometry.h"

#include <array>
#include <cstddef>
#include <vector>

class BpxSurface3d;
class BpxTpFace;

namespace bpx::mesh
{
class BpxPatchGridMesher
{
public:
    BpxPatchGridMesher() noexcept {}

    bool BuildParametricPatchGrid(const BpxTpFace& face,
                                  const BpxSurface3d& surface,
                                  const detail::RingData& outer,
                                  const std::vector<detail::RingData>& holes,
                                  detail::FaceData& data,
                                  BpxMeshStatus& status) const;

private:
    BpxMeshTopologyOps m_TopologyOps;
    BpxMeshTriangulationOps m_TriangulationOps;
    BpxMeshMath m_Math;
    BpxMeshUvGeometry m_UvGeometry;

    bool Fail(detail::FaceData& data,
              std::size_t nodeMark,
              std::size_t triMark,
              int stage) const;
    std::size_t FindExtreme(const std::vector<detail::Point2d>& ring,
                            double su,
                            double sv) const;
    bool FindPatchCorners(const std::vector<detail::Point2d>& ring,
                          std::array<std::size_t, 4>& corners) const;

    bool SameUv(const detail::Point2d& a,
                const detail::Point2d& b,
                double weld) const;
};
}  // namespace bpx::mesh

#endif  // BPX_PATCH_GRID_MESHER_H_INCLUDED
