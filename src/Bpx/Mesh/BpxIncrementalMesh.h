/**
 * @file BpxIncrementalMesh.h
 * @brief 增量式 B-rep 面网格化：平面裁剪 / 圆柱展开 / 通用参数 fallback
 */
#ifndef BPX_MESH_INCREMENTALMESH_H_INCLUDED
#define BPX_MESH_INCREMENTALMESH_H_INCLUDED

#include "BpxCore.h"
#include "BpxMesh.h"
#include "BpxMeshSeamRegistry.h"
#include "BpxMeshStatus.h"
#include "BpxMeshTriangle.h"
#include "BpxTpFace.h"
#include "BpxPoint3d.h"
#include "BpxTpShell.h"

#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <vector>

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
        std::size_t segmentsPerEdge = 16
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
    bpx::mesh::BpxSeamReport ValidateSeams() const;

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
        FaceSignature Signature;
        bool Valid = false;
    };

    bool BuildFaceMesh(const BpxTpFace& face,
                       double linearDeflection,
                       double angularDeflection,
                       BpxFaceMesh& mesh) const;

    /// BpxFaceMesh → BpxMesh（节点/三角形/边界边/状态）
    static BpxMesh MakeRenderMesh(const BpxFaceMesh& mesh);

    void InvalidateMerged() const noexcept;

    FaceSignature MakeSignature(const BpxTpFace& face) const;

private:
    double m_LinearDeflection;
    double m_AngularDeflection;
    std::size_t m_SegmentsPerEdge;
    bool m_Done = false;

    // 以对象地址作缓存主键，避免不同 Storage 中相同 FaceId 冲突。
    std::unordered_map<const BpxTpFace*, FaceRecord> m_Records;
    std::vector<const BpxTpFace*> m_Order;

    mutable BpxMesh m_Merged;
    mutable bool m_MergedValid = false;
};

#endif // BPX_MESH_INCREMENTALMESH_H_INCLUDED
