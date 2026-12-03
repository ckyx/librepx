/**
 * @file BpxIncrementalMesh.h
 * @brief 增量式 B-rep 面网格化：平面裁剪 / 圆柱展开 / 通用参数 fallback
 */
#ifndef BPX_MESH_INCREMENTALMESH_H_INCLUDED
#define BPX_MESH_INCREMENTALMESH_H_INCLUDED

#include "BpxCore.h"
#include "BpxFaceMesher.h"
#include "BpxMesh.h"
#include "BpxMeshSampling.h"
#include "BpxTpFace.h"
#include "BpxPoint3d.h"
#include "BpxTpShell.h"

#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#include "BpxNs.h"

namespace BpxNsMesh
{

struct BpxFaceMesh
{
    BpxId FaceId = 0;
    std::vector<BpxPoint3d> Nodes;
    std::vector<BpxMeshTriangle> Triangles;
    BpxMeshStatus Status = BpxMeshStatus::Empty;  ///< 本面网格化结果

    std::size_t NodeCount() const noexcept;
    std::size_t TriangleCount() const noexcept;
    bool IsEmpty() const noexcept;
};

class BpxIncrementalMesh final
{
public:
    explicit BpxIncrementalMesh(
        double linearDeflection = 0.1,
        double angularDeflection = 0.5,
        std::size_t segmentsPerEdge = 24
    );

    void SetLinearDeflection(double value);
    void SetAngularDeflection(double value);

    double LinearDeflection() const noexcept;
    double AngularDeflection() const noexcept;

    /// 每边期望分段数的下界（仅作结构化网格提示，不改变自适应采样上限）
    std::size_t SegmentsPerEdge() const noexcept;

    bool Perform(const BpxTpShell& shell);
    bool PerformFace(const BpxTpFace& face);
    void Clear() noexcept;

    bool IsDone() const noexcept;
    std::size_t FaceCount() const noexcept;
    std::size_t TriangleCount() const noexcept;

    const BpxFaceMesh* FindFaceMesh(BpxId faceId) const noexcept;
    const BpxFaceMesh& FaceMeshAt(std::size_t index) const;

    /**
     * @brief 取第 index 张面的 Mesh 层网格（节点/三角形/边界）
     * @note  与 FaceMeshAt() 是同一份数据的两种视图：前者便于内核统计，
     *        后者便于渲染与 STL 输出（带边界边与状态查询）。
     */
    const BpxMesh& MeshAt(std::size_t index) const;

    /**
     * @brief 把全部成功面的网格拼接并焊接成一张整件网格
     * @note  结果按 (linear, angular) 缓存，几何或参数变化后自动重算；
     *        焊接容差取 1e-9 mm，仅合并坐标完全相同的接缝节点。
     */
    const BpxMesh& MergedMesh() const;

    /**
     * @brief 校验壳内共享边两侧的采样器与实际面网格是否逐段一致
     * @return 接缝报告；没有共享边时返回空的合法报告
     */
    BpxNsMesh::BpxSeamReport ValidateSeams() const;

    /**
     * @brief 第 index 张面的网格化耗时（六段分解）
     * @note  失败的面也有记录：只累加已走过的阶段，Sum() 可能小于 Total；
     *        缓存命中（几何未变）时不重算，返回上次的耗时。
     */
    const BpxNsMesh::BpxMeshTiming& FaceTimingAt(std::size_t index) const;

    /// 全部面的耗时累加（逐段求和，Total 也累加），可直接用于性能打点
    BpxNsMesh::BpxMeshTiming TotalTiming() const;

private:
    struct SignatureItem
    {
        const void* Object = nullptr;
        std::uint64_t Data = 0;
    };

    struct FaceSignature
    {
        std::vector<SignatureItem> Items;
        double LinearDeflection = 0.0;
        double AngularDeflection = 0.0;

        bool Equals(const FaceSignature& other) const noexcept;
    };

    struct FaceRecord
    {
        BpxFaceMesh Mesh;
        /// 同一份几何的 Mesh 层视图（边界边/状态查询/渲染入口）
        BpxMesh Render;
        /// 本面六段耗时（网格化时写入，缓存命中时沿用）
        BpxNsMesh::BpxMeshTiming Timing;
        FaceSignature Signature;
        bool Valid = false;
    };

    bool BuildFaceMesh(const BpxTpFace& face,
                       double linearDeflection,
                       double angularDeflection,
                       BpxFaceMesh& mesh,
                       BpxNsMesh::BpxMeshTiming& timing) const;

    /// BpxFaceMesh → BpxMesh（节点/三角形/边界边/状态）
    static BpxMesh MakeRenderMesh(const BpxFaceMesh& mesh);

    void InvalidateMerged() const noexcept;

    FaceSignature MakeSignature(const BpxTpFace& face) const;

private:
    double m_LinearDeflection;
    double m_AngularDeflection;
    std::size_t m_SegmentsPerEdge;
    bool m_Done = false;

    /// 整件目标元件边长；0 表示没有整件尺度可用（按面自身尺度自适应）
    double m_TargetEdge = 0.0;

    /// 允许按元件尺寸加密的边界边（两侧面都非平面）；由 Perform(shell) 重建
    std::unordered_set<const BpxTpEdge*> m_EdgeRefineSet;

    // 以对象地址作缓存主键，避免不同 Storage 中相同 FaceId 冲突。
    std::unordered_map<const BpxTpFace*, FaceRecord> m_Records;
    std::vector<const BpxTpFace*> m_Order;

    mutable BpxMesh m_Merged;
    mutable bool m_MergedValid = false;
};

/**
 * @brief 纯拼接：节点、三角形、法向依次追加，下标整体平移
 * @note  不做任何按距离的顶点吸附；接缝闭合由共享边采样保证
 */
BpxMesh MergeFaceMeshes(const std::vector<const BpxMesh*>& faces);

/**
 * @brief 焊接合并：按位置把重复节点并到同一全局下标
 * @param snap 位置判同容差（mm）
 * @note  折角两侧法向不同，因此法向随三角形逐角保存到 CornerNormals()
 */
BpxMesh MergeFaceMeshesWelded(const std::vector<const BpxMesh*>& faces,
                              double snap);

/**
 * @brief 逐顶点法向平滑（Phong 着色用）
 *
 * @note  已迁出为独立算法类 BpxSmoothNormals（BpxSmoothNormals.h），
 *        平滑只依赖 BpxMesh 的角法向，与增量网格化流程无关。
 */

}  // namespace BpxNsMesh
#endif // BPX_MESH_INCREMENTALMESH_H_INCLUDED
