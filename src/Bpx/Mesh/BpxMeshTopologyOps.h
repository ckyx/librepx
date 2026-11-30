/**
 * @file BpxMeshTopologyOps.h
 * @brief 网格拓扑修整与结构网格生成算法类
 *
 * 从 BpxMeshFaceMesher.cpp 的匿名命名空间迁入，所有能力都是该类的普通
 * const 成员函数，不依赖文件级 static/自由函数状态。
 */
#ifndef BPX_MESH_TOPOLOGY_OPS_H_INCLUDED
#define BPX_MESH_TOPOLOGY_OPS_H_INCLUDED

#include "BpxMeshFaceMesher.h"
#include "BpxMeshFaceMesherInternal.h"

#include <cstdint>
#include <vector>

class BpxSurface3d;
class BpxTpFace;

namespace bpx::mesh
{
class BpxMeshTopologyOps
{
public:
    bool IsDegenerate(const BpxMesh& mesh,
                      std::uint32_t a,
                      std::uint32_t b,
                      std::uint32_t c,
                      double* areaSquared = nullptr) const;

    void AppendTriangle(BpxMesh& mesh,
                        std::uint32_t a,
                        std::uint32_t b,
                        std::uint32_t c,
                        const BpxVector3d& reference) const;

    void DropDuplicateTriangles(BpxMesh& mesh) const;
    void SplitThinTriangles(const BpxSurface3d& surface,
                            detail::FaceData& data,
                            double linearDeflection,
                            bool curved,
                            std::size_t maxTriangles = 0) const;
    void CompactUnusedNodes(detail::FaceData& data,
                            detail::RingData* ring = nullptr) const;
    void FinalizeNormals(BpxMesh& mesh) const;
    void FillAnalyticNormals(const BpxSurface3d& surface,
                             const std::vector<detail::Point2d>& uv,
                             BpxMesh& mesh) const;

    double BoundingWidth(const std::vector<detail::Point2d>& ring,
                         double& widthU,
                         double& widthV) const;

    bool BuildStructuredGrid(const BpxTpFace& face,
                             const BpxSurface3d& surface,
                             const detail::RingData& outer,
                             detail::FaceData& data,
                             double eps,
                             const BpxFaceMeshOptions& options) const;
};
}  // namespace bpx::mesh

#endif  // BPX_MESH_TOPOLOGY_OPS_H_INCLUDED
