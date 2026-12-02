/**
 * @file BpxFaceMeshBuilder.h
 * @brief 单面网格主入口类
 *
 * 从 BpxMeshDispatch.inc 迁入。路径派发、参数窗口、质量比较和内部边细分
 * 全部封装为本类成员；具体算法通过成员对象复用已有类，不再依赖文件级
 * 静态函数或 .inc 文本包含。
 * 方法选择在 BpxMesherFactory（按 STEP 面型 + 有无内环），本类只管编排。
 */
#ifndef BPX_FACE_MESH_BUILDER_H_INCLUDED
#define BPX_FACE_MESH_BUILDER_H_INCLUDED

#include "BpxBandGridMesher.h"
#include "BpxFaceMesher.h"
#include "BpxMeshPostProcess.h"
#include "BpxFacetRefiner.h"
#include "BpxHoleMesher.h"
#include "BpxMesh.h"
#include "BpxMeshRobust.h"
#include "BpxMeshSampling.h"
#include "BpxTopologyOps.h"
#include "BpxTriangulationOps.h"
#include "BpxPlanarMesher.h"
#include "BpxRuledMesher.h"

#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <unordered_map>
#include <vector>
#include "BpxNs.h"

namespace BpxNsGeometry { class BpxSurface3d; }
namespace BpxNsTopology { class BpxTpFace; }
namespace BpxNsMesh
{

class BpxEdgeSampler;
class BpxFaceMesh;


/// 参数域兜底：裁剪失败或没有对应面型时的"未强制裁剪"网格
class BpxFallbackMesher
{
public:
    BpxFallbackMesher() noexcept {}

    bool BuildParametricFallback(const BpxTpFace& face,
                                 double linearDeflection,
                                 double angularDeflection,
                                 std::size_t maxTriangles,
                                 BpxNsMeshDetail::FaceData& data) const;

private:
    BpxTopologyOps m_TopologyOps;
    BpxTriangulationOps m_TriangulationOps;
    BpxMeshMath m_Math;
    BpxMeshGeometry m_Geometry;
    BpxTraitsAnalyzer m_Traits;

    std::uint32_t AddNode(const BpxSurface3d& surface,
                          BpxNsMeshDetail::FaceData& data,
                          double u,
                          double v) const;
    int Segments(int cells) const;
    void CurvatureCellCounts(const BpxSurface3d& surface,
                             double u0, double u1,
                             double v0, double v1,
                             double deflection,
                             int& cellsU, int& cellsV) const;
    bool BuildFullDevelopableStrip(const BpxTpFace& face,
                                   const BpxSurface3d& surface,
                                   BpxNsMeshDetail::FaceData& data,
                                   double u0, double u1,
                                   double v0, double v1,
                                   double linearDeflection) const;
    void ExpandDomainFromWires(const BpxTpFace& face,
                               const BpxSurface3d& surface,
                               double& uMin, double& uMax,
                               double& vMin, double& vMax) const;
};

}  // namespace BpxNsMesh

namespace BpxNsMeshDetail
{
/// 在 ParameterDomain 上均匀采样；不做线框裁剪，成功时 Status=UntrimmedFallback
bool BuildParametricFallback(const BpxTpFace& face,
                             double linearDeflection,
                             BpxFaceMesh& mesh);
}  // namespace BpxNsMeshDetail

namespace BpxNsMesh
{

class BpxMeshFinalizer
{
public:
    BpxMesh Finalize(const BpxTpFace& face,
                     const BpxSurface3d& surface,
                     const BpxMeshOptions& options,
                     const std::vector<BpxNsMeshDetail::RingData>& rings,
                     BpxNsMeshDetail::FaceData& data,
                     const char*& usedPath,
                     BpxMeshStatus& status) const;

private:
    BpxTopologyOps m_TopologyOps;
    BpxTriangulationOps m_TriangulationOps;
    BpxFacetRefiner m_FacetRefiner;
    BpxFallbackMesher m_FallbackMesher;
    BpxMeshMath m_Math;

    BpxMeshAcceptance Reaccept(
        const BpxSurface3d& surface,
        const BpxMeshOptions& options,
        const std::vector<std::vector<BpxPoint3d>>& ringPoints,
        const BpxNsMeshDetail::FaceData& data) const;
    void ResetToRingNodes(const std::vector<BpxNsMeshDetail::RingData>& rings,
                          BpxNsMeshDetail::FaceData& data) const;
};
class BpxFaceMeshBuilder
{
public:
    BpxFaceMeshBuilder() noexcept
        : m_Post(m_TopologyOps, m_TriangulationOps, m_FacetRefiner,
                 m_FallbackMesher, m_Math)
    {
    }

    BpxMesh BuildFaceMesh(const BpxTpFace& face,
                          const BpxMeshOptions& options,
                          BpxEdgeSampler& sampler,
                          BpxMeshTiming* timing = nullptr) const;

private:
    BpxMeshFinalizer m_Finalizer;
    BpxTopologyOps m_TopologyOps;
    BpxTriangulationOps m_TriangulationOps;
    BpxMeshGeometry m_Geometry;
    BpxFacetRefiner m_FacetRefiner;
    BpxFallbackMesher m_FallbackMesher;
    BpxPlanarMesher m_PlanarMesher;
    BpxRingPreparer m_RingPreparer;
    BpxRuledMesher m_RuledMesher;
    BpxTraitsAnalyzer m_SurfaceTraits;
    BpxHolePunchMesher m_HolePunchMesher;
    BpxBandGridMesher m_BandGridMesher;
    BpxMeshMath m_Math;
    /// 后处理（边界修复 / 内部优化 / 针状清理 / 平面族收尾）单独一类
    BpxMeshPostProcess m_Post;

    BpxNsMeshDetail::ParamWindow ComputeNativeWindow(
        const BpxTpFace& face,
        const BpxSurface3d& surface,
        BpxEdgeSampler& sampler,
        const BpxNsMeshDetail::ParamWindow& fallback) const;
};

}  // namespace BpxNsMesh
#endif  // BPX_FACE_MESH_BUILDER_H_INCLUDED
