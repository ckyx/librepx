/**
 * @file BpxMeshFaceMesher.h
 * @brief 单面网格化流水线：共享边 → UV 裁剪域 → 三角化 → 法向/轮廓
 */
#ifndef BPX_MESH_FACEMESHER_H_INCLUDED
#define BPX_MESH_FACEMESHER_H_INCLUDED

#include "BpxMesh.h"

#include <cstddef>

class BpxTpFace;

namespace bpx::mesh
{
class BpxEdgeSampler;

struct BpxFaceMeshOptions
{
    double LinearDeflection = 0.1;
    double AngularDeflection = 0.5;
    int SegmentsPerEdge = 16;

    /// 曲率自适应四叉树的最大细分级数（0 表示不细化；内部上限 8）
    int MaxRefinementLevel = 3;
    /// 单面三角形硬上限；0 表示不限制。达到上限后停止插点，保留已生成部分
    std::size_t MaxTriangles = 200000;
    /// 允许的最短三角形边长；0 表示不限制
    double MinEdgeLength = 0.0;
    /// 是否允许在裁剪环的直边上单面插入边界点。壳网格必须关闭，否则
    /// 相邻面拿到不同分段数，出现 T-junction；单面网格可以开启以恢复
    /// 直边附近的三角形密度。
    bool AllowBoundaryRefine = true;

    /// 网格纵横比口径（原 BPX_GRID_ASPECT / BPX_COLGRID_ASPECT）
    double GridAspect = 4.0;
    double ColumnGridAspect = 4.0;

    /// 收尾顶点收缩轮数；0 表示关闭（原 BPX_NO_COLLAPSE）
    int CollapsePasses = 3;
};

/// 单张面的网格化会话配置载体。后续阶段会把 FaceData、环、状态等逐步
/// 搬入该类；当前先把此前 thread_local 的隐式选项收敛到显式对象。
class FaceMeshSession
{
public:
    explicit FaceMeshSession(const BpxFaceMeshOptions& options) noexcept
        : m_Options(options)
    {
    }

    const BpxFaceMeshOptions& Options() const noexcept { return m_Options; }

private:
    const BpxFaceMeshOptions& m_Options;
};

/// 网格化一张面；不修改拓扑。失败时返回带状态的空网格
BpxMesh BuildFaceMesh(const BpxTpFace& face,
                      const BpxFaceMeshOptions& options,
                      BpxEdgeSampler& sampler);

}  // namespace bpx::mesh

#endif  // BPX_MESH_FACEMESHER_H_INCLUDED
