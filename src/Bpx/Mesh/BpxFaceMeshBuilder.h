/**
 * @file BpxFaceMeshBuilder.h
 * @brief 单面网格主入口类
 *
 * 从 BpxMeshDispatch.inc 迁入。路径派发、参数窗口、质量比较和内部边细分
 * 全部封装为本类成员；具体算法通过成员对象复用已有类，不再依赖文件级
 * 静态函数或 .inc 文本包含。
 */
#ifndef BPX_FACE_MESH_BUILDER_H_INCLUDED
#define BPX_FACE_MESH_BUILDER_H_INCLUDED

#include "BpxAnnulusStitchMesher.h"
#include "BpxClippedBandGridMesher.h"
#include "BpxCoonsBandMesher.h"
#include "BpxColumnBandGridMesher.h"
#include "BpxFaceMeshFinalizer.h"
#include "BpxFacetRefiner.h"
#include "BpxFallbackMesher.h"
#include "BpxMeshFaceMesher.h"
#include "BpxMeshFaceMesherInternal.h"
#include "BpxMeshMath.h"
#include "BpxMeshTopologyOps.h"
#include "BpxMeshTriangulationOps.h"
#include "BpxPatchGridMesher.h"
#include "BpxPlanarMesher.h"
#include "BpxRingPreparer.h"
#include "BpxRuledMesher.h"
#include "BpxSurfaceTraitsAnalyzer.h"
#include "BpxTrimmedBandGridMesher.h"

#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <unordered_map>
#include <vector>

class BpxEdgeSampler;
class BpxSurface3d;
class BpxTpFace;

namespace bpx::mesh
{

class BpxFaceMeshBuilder
{
public:
    BpxFaceMeshBuilder() noexcept {}

    BpxMesh BuildFaceMesh(const BpxTpFace& face,
                          const BpxFaceMeshOptions& options,
                          BpxEdgeSampler& sampler) const;

private:
    mutable BpxFaceMeshFinalizer m_Finalizer;
    BpxMeshTopologyOps m_TopologyOps;
    BpxMeshTriangulationOps m_TriangulationOps;
    BpxMeshGeometry m_Geometry;
    BpxFacetRefiner m_FacetRefiner;
    BpxFallbackMesher m_FallbackMesher;
    BpxPatchGridMesher m_PatchGridMesher;
    BpxPlanarMesher m_PlanarMesher;
    BpxRingPreparer m_RingPreparer;
    BpxRuledMesher m_RuledMesher;
    BpxSurfaceTraitsAnalyzer m_SurfaceTraits;
    BpxTrimmedBandGridMesher m_TrimmedBandGridMesher;
    BpxCoonsBandMesher m_CoonsBandMesher;
    BpxAnnulusStitchMesher m_AnnulusStitchMesher;
    BpxColumnBandGridMesher m_ColumnBandGridMesher;
    BpxClippedBandGridMesher m_ClippedBandGridMesher;
    BpxMeshMath m_Math;
    BpxMeshTopoKeys m_Keys;

    const std::vector<detail::Point2d>& StructureUvOf(
        const detail::RingData& ring) const;
    double Cross2(const detail::Point2d& a,
                  const detail::Point2d& b,
                  const detail::Point2d& c) const;
    detail::ParamWindow ComputeNativeWindow(
        const BpxTpFace& face,
        const BpxSurface3d& surface,
        BpxEdgeSampler& sampler,
        const detail::ParamWindow& fallback) const;
    /// 候选派发与择优：依次让每条生成路径在"同一基线"上产出候选，统一验收、
    /// 统一评分，只把分数最高的整表快照装回。调用顺序只在分数并列时起作用。
    /// @return true 表示已选出候选并装回 data.Mesh；false 表示交给参数化兜底
    bool BuildBestCandidate(const BpxTpFace& face,
                            const BpxSurface3d& surface,
                            std::vector<detail::RingData>& rings,
                            detail::FaceData& data,
                            const BpxFaceMeshOptions& options,
                            const SurfaceTraits& traits,
                            BpxMeshStatus& status,
                            const char*& usedPath) const;    /// 环节点必须落在网格边界上：先沿最近的边界边补点，补不上就整体重网格，
    /// 再不行走参数化兜底。判据只看拓扑（边的使用次数）。
    /// @return true 继续流水线；false 已产出兜底网格，调用方直接返回 data.Mesh
    bool RepairRingBoundary(const BpxTpFace& face,
                            const BpxSurface3d& surface,
                            std::vector<detail::RingData>& rings,
                            detail::FaceData& data,
                            const BpxFaceMeshOptions& options,
                            BpxMeshStatus& status,
                            const char*& usedPath) const;
    /// 局部质量优化：内部顶点 Laplacian 光滑并投影回曲面，内部边做"最大化
    /// 最小角"的翻边，最后收缩退化顶点。环上节点一律不动，拓扑/接缝/孔洞不变。
    void RefineFaceInterior(const BpxSurface3d& surface,
                            const std::vector<detail::RingData>& rings,
                            detail::FaceData& data,
                            const BpxFaceMeshOptions& options) const;
    /// 环边界边长（去掉近零长度后）的中位数；不足 8 条时返回 0，调用方据此
    /// 跳过“最大边 / 中位边长”的细化判据。
    double RingMedianBoundaryEdge(
        const std::vector<detail::RingData>& rings) const;
    /// 平面/平面分支这条"不走候选评分"的路径共用的收尾：
    /// 去重 → 细条劈分 → 定向统一 → 法向 → 边界边 → 状态。
    void FinishPathMesh(const BpxSurface3d& surface,
                        detail::FaceData& data,
                        const BpxFaceMeshOptions& options,
                        bool developable) const;    /// 从 triStart 起的三角形的最长边；用于“最大边 / 环上中位边长”的细化判据
    double MaxEdgeFrom(const BpxMesh& mesh, std::size_t triStart) const;
    void SplitMarkedEdges(
        detail::FaceData& data,
        std::size_t triStart,
        const std::unordered_map<std::uint64_t, std::uint32_t>& midpoints) const;
    bool RefineLongInteriorEdges(const BpxSurface3d& surface,
                                 detail::FaceData& data,
                                 std::size_t triStart,
                                 std::size_t ringNodeCount,
                                 double target,
                                 int rounds,
                                 std::size_t maxTriangles = 0) const;
};
}  // namespace bpx::mesh

#endif  // BPX_FACE_MESH_BUILDER_H_INCLUDED
