/**
 * @file BpxMeshSeamRegistry.h
 * @brief 壳级共享边反向索引与接缝校验
 *
 * @details
 *   两层校验：
 *   1. 采样器层：同一条边被两侧 CoEdge 取用时点集必须一致（方向可反）；
 *   2. 实际网格层：两侧面网格中落在该边上的边界段集合必须逐段相同。
 *   第二层专门防"采样器一致、面网格却另排了一套边界点"的历史问题。
 */
#ifndef BPX_MESH_SEAMREGISTRY_H_INCLUDED
#define BPX_MESH_SEAMREGISTRY_H_INCLUDED

#include "BpxCore.h"
#include "BpxMesh.h"

#include <cstddef>
#include <string>
#include <unordered_map>
#include <vector>

class BpxTpCoEdge;
class BpxTpEdge;
class BpxTpFace;
class BpxTpShell;
class BpxTpWire;

namespace bpx::mesh
{
class BpxEdgeSampler;

struct BpxSeamIssue
{
    const BpxTpEdge* Edge = nullptr;
    BpxId EdgeId = 0;
    std::string Message;
};

class BpxSeamReport
{
public:
    std::size_t SharedEdgeCount = 0;
    std::vector<BpxSeamIssue> Issues;

    bool IsValid() const noexcept { return Issues.empty(); }
    std::size_t IssueCount() const noexcept { return Issues.size(); }

    std::string ToString() const;
};

class BpxSeamRegistry
{
public:
    void Build(const BpxTpShell& shell);
    void Build(const std::vector<const BpxTpFace*>& faces);

    std::size_t SharedEdgeCount() const noexcept { return m_Shared.size(); }

    /// 只核对采样器层
    BpxSeamReport Validate(BpxEdgeSampler& sampler) const;

    /// 核对实际面网格在共享边上的边界段集合
    BpxSeamReport ValidateMeshes(
        BpxEdgeSampler& sampler,
        double linearDeflection,
        const std::unordered_map<const BpxTpFace*, const BpxMesh*>& meshes) const;

private:
    struct Use
    {
        const BpxTpFace* Face = nullptr;
        const BpxTpCoEdge* CoEdge = nullptr;
    };

    void AddWire(const BpxTpFace& face, const BpxTpWire& wire);

private:
    std::unordered_map<const BpxTpEdge*, std::vector<Use>> m_Uses;
    std::vector<const BpxTpEdge*> m_Shared;
};
}  // namespace bpx::mesh

// 便利别名：接缝报告属于网格会话的对外结果，调用方按全局名使用
using BpxSeamIssue = bpx::mesh::BpxSeamIssue;
using BpxSeamReport = bpx::mesh::BpxSeamReport;
using BpxSeamRegistry = bpx::mesh::BpxSeamRegistry;

#endif  // BPX_MESH_SEAMREGISTRY_H_INCLUDED
