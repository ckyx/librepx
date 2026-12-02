/**
 * @file BpxMeshPostProcess.h
 * @brief 面网格后处理：环边界修复、内部优化（含针状清理）、平面族收尾
 *
 * 与流水线编排分开：这里只处理"网格已经出来之后"的拓扑与质量，不再决定走哪条
 * 三角化路径。BpxFaceMeshBuilder 只持有一个实例，按阶段调用。
 */
#ifndef BPX_MESH_POSTPROCESS_H_INCLUDED
#define BPX_MESH_POSTPROCESS_H_INCLUDED

#include "BpxFaceMesher.h"
#include "BpxFacetRefiner.h"
#include "BpxMeshDomain.h"
#include "BpxTopologyOps.h"
#include "BpxTriangulationOps.h"

#include <cstddef>
#include <vector>
#include "BpxNs.h"

namespace BpxNsGeometry { class BpxSurface3d; }
namespace BpxNsTopology { class BpxTpFace; }
namespace BpxNsMesh
{

class BpxFaceMesh;

class BpxFallbackMesher;

class BpxMeshPostProcess
{
public:
    /// 工具全部来自 Builder 持有的那一套，本类只借用不新造
    BpxMeshPostProcess(BpxTopologyOps& topologyOps,
                           BpxTriangulationOps& triangulationOps,
                           BpxFacetRefiner& facetRefiner,
                           BpxFallbackMesher& fallbackMesher,
                           BpxMeshMath& math) noexcept;

    /// 环上的每个节点都必须落在网格边界上：先沿最近的边界边补点，补不上就
    /// 整体重网格，再不行走参数化兜底。判据只看拓扑（边的使用次数）。
    /// @return true 继续流水线；false 已产出兜底网格，调用方直接返回 data.Mesh
    bool RepairRingBoundary(const BpxTpFace& face,
                            const BpxSurface3d& surface,
                            std::vector<BpxNsMeshDetail::RingData>& rings,
                            BpxNsMeshDetail::FaceData& data,
                            const BpxMeshOptions& options,
                            BpxMeshStatus& status,
                            const char*& usedPath) const;

    /// 局部质量优化：内部顶点 Laplacian 光滑并投影回曲面，内部边做"最大化
    /// 最小角"的翻边，最后收缩退化顶点。环上节点一律不动，拓扑/接缝/孔洞不变。
    /// @param needlesOnly 只做针状片收缩（不光滑、不翻边），结构网格的行列与
    ///        1 排条带都不变
    void RefineFaceInterior(const BpxSurface3d& surface,
                            const std::vector<BpxNsMeshDetail::RingData>& rings,
                            BpxNsMeshDetail::FaceData& data,
                            const BpxMeshOptions& options,
                            bool needlesOnly = false) const;

    /// 针状三角清理：长边远大于高的面片在屏幕上退化成一条线，看着像"空面片"。
    void SlimNeedles(const BpxSurface3d& surface,
                     const std::vector<BpxNsMeshDetail::RingData>& rings,
                     BpxNsMeshDetail::FaceData& data,
                     const BpxMeshOptions& options) const;

    /// 平面族这条"不走收尾修整"的路径共用的收尾：
    /// 去重 → 细条劈分 → 定向统一 → 法向 → 边界边 → 状态。
    void FinishPathMesh(const BpxSurface3d& surface,
                        BpxNsMeshDetail::FaceData& data,
                        const BpxMeshOptions& options,
                        bool developable) const;

private:
    BpxTopologyOps& m_TopologyOps;
    BpxTriangulationOps& m_TriangulationOps;
    BpxFacetRefiner& m_FacetRefiner;
    BpxFallbackMesher& m_FallbackMesher;
    BpxMeshMath& m_Math;
    BpxMeshTopoKeys m_Keys;
};

}  // namespace BpxNsMesh
#endif  // BPX_MESH_POSTPROCESS_H_INCLUDED
