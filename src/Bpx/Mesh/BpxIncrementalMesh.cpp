#include "BpxIncrementalMesh.h"

#include "BpxCylinderSurface.h"
#include "BpxMeshBoundary.h"
#include "BpxMeshDiagnostics.h"
#include "BpxMeshFaceMesher.h"
#include "BpxMeshMerge.h"
#include "BpxMeshPredicates.h"
#include "BpxMeshSampling.h"
#include "BpxMeshSurface.h"
#include "BpxMeshTriangulate.h"
#include "BpxMeshTypes.h"
#include "BpxPlaneSurface.h"
#include "BpxTpCoEdge.h"
#include "BpxTpEdge.h"
#include "BpxTpWire.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <stdexcept>
#include <unordered_map>
#include <utility>
#include <vector>

std::size_t BpxFaceMesh::NodeCount() const noexcept { return Nodes.size(); }
std::size_t BpxFaceMesh::TriangleCount() const noexcept { return Triangles.size(); }
bool BpxFaceMesh::IsEmpty() const noexcept { return Triangles.empty(); }

BpxMesh BpxIncrementalMesh::MakeRenderMesh(const BpxFaceMesh& mesh)
{
    BpxMesh result;
    result.AssignNodes(mesh.Nodes);
    result.Triangles() = mesh.Triangles;
    result.SetStatus(mesh.Status);
    bpx::mesh::detail::BuildBoundaryEdges(result);
    return result;
}

void BpxIncrementalMesh::InvalidateMerged() const noexcept
{
    m_MergedValid = false;
    m_Merged.Clear();
}

const BpxMesh& BpxIncrementalMesh::MeshAt(std::size_t index) const
{
    const BpxTpFace* face = m_Order.at(index);
    const FaceRecord& record = m_Records.at(face);
    if (!record.Valid)
        throw std::out_of_range(
            "BpxIncrementalMesh: face mesh at index is not valid");
    return record.Render;
}

const BpxMesh& BpxIncrementalMesh::MergedMesh() const
{
    if (m_MergedValid)
        return m_Merged;

    std::vector<const BpxMesh*> meshes;
    meshes.reserve(m_Order.size());
    for (const BpxTpFace* face : m_Order)
    {
        const auto it = m_Records.find(face);
        if (it != m_Records.end() && it->second.Valid &&
            !it->second.Render.IsEmpty())
            meshes.push_back(&it->second.Render);
    }

    // 接缝节点本来就由共享边采样保证逐位相等，焊接容差只用于吸收
    // 浮点末位噪声（1e-9 mm），不做几何近似合并。
    constexpr double kWeldSnap = 1e-9;
    m_Merged = meshes.empty()
        ? BpxMesh{}
        : bpx::mesh::MergeFaceMeshesWelded(meshes, kWeldSnap);
    m_MergedValid = true;
    return m_Merged;
}

bpx::mesh::BpxSeamReport BpxIncrementalMesh::ValidateSeams() const
{
    bpx::mesh::BpxSeamRegistry registry;
    registry.Build(m_Order);

    bpx::mesh::BpxEdgeSampler sampler(m_LinearDeflection, m_AngularDeflection);

    std::unordered_map<const BpxTpFace*, const BpxMesh*> meshes;
    for (const BpxTpFace* face : m_Order)
    {
        const auto it = m_Records.find(face);
        if (it != m_Records.end() && it->second.Valid)
            meshes.emplace(face, &it->second.Render);
    }

    return registry.ValidateMeshes(sampler, m_LinearDeflection, meshes);
}

BpxIncrementalMesh::BpxIncrementalMesh(double linearDeflection,
                                       double angularDeflection,
                                       std::size_t segmentsPerEdge)
    : m_LinearDeflection(linearDeflection),
      m_AngularDeflection(angularDeflection),
      m_SegmentsPerEdge(segmentsPerEdge)
{
    bpx::mesh::detail::ValidateDeflection(
        m_LinearDeflection, "linear deflection");
    bpx::mesh::detail::ValidateDeflection(
        m_AngularDeflection, "angular deflection");
    if (m_AngularDeflection > 3.14159265358979323846)
        throw std::invalid_argument(
            "BpxIncrementalMesh: angular deflection must not exceed pi");
    if (m_SegmentsPerEdge < 1)
        throw std::invalid_argument(
            "BpxIncrementalMesh: segments per edge must be at least 1");
}

std::size_t BpxIncrementalMesh::SegmentsPerEdge() const noexcept
{
    return m_SegmentsPerEdge;
}

void BpxIncrementalMesh::SetLinearDeflection(double value)
{
    bpx::mesh::detail::ValidateDeflection(value, "linear deflection");
    if (value == m_LinearDeflection) return;
    m_LinearDeflection = value;
    for (auto& entry : m_Records) entry.second.Valid = false;
    m_Done = false;
    InvalidateMerged();
}

void BpxIncrementalMesh::SetAngularDeflection(double value)
{
    bpx::mesh::detail::ValidateDeflection(value, "angular deflection");
    if (value > 3.14159265358979323846)
        throw std::invalid_argument(
            "BpxIncrementalMesh: angular deflection must not exceed pi");
    if (value == m_AngularDeflection) return;
    m_AngularDeflection = value;
    for (auto& entry : m_Records) entry.second.Valid = false;
    m_Done = false;
    InvalidateMerged();
}

double BpxIncrementalMesh::LinearDeflection() const noexcept { return m_LinearDeflection; }
double BpxIncrementalMesh::AngularDeflection() const noexcept { return m_AngularDeflection; }

bool BpxIncrementalMesh::Perform(const BpxTpShell& shell)
{
    if (shell.IsEmpty())
    {
        m_Records.clear();
        m_Order.clear();
        m_Done = false;
        InvalidateMerged();
        return false;
    }

    // 本次壳的面集合；成功遍历后再移除已不属于该壳的缓存。
    std::vector<const BpxTpFace*> current;
    current.reserve(shell.FaceCount());
    bool success = true;

    for (std::size_t i = 0; i < shell.FaceCount(); ++i)
    {
        const BpxTpFace& face = shell.GetFace(i);
        current.push_back(&face);
        if (!PerformFace(face))
            success = false;
    }

    for (auto it = m_Records.begin(); it != m_Records.end();)
    {
        if (std::find(current.begin(), current.end(), it->first) == current.end())
            it = m_Records.erase(it);
        else
            ++it;
    }
    m_Order.swap(current);
    m_Done = success;
    return success;
}

bool BpxIncrementalMesh::PerformFace(const BpxTpFace& face)
{
    const FaceSignature signature = MakeSignature(face);
    auto found = m_Records.find(&face);

    if (found != m_Records.end() &&
        found->second.Valid &&
        found->second.Signature.Equals(signature))
    {
        const bool ok = !found->second.Mesh.IsEmpty();
        m_Done = ok;
        return ok;
    }

    // 先在局部对象中构建，只有完成后才替换缓存，保证失败不破坏旧网格。
    FaceRecord candidate;
    candidate.Mesh.FaceId = face.Id();
    const bool ok = BuildFaceMesh(
        face, m_LinearDeflection, m_AngularDeflection, candidate.Mesh);
    candidate.Render = MakeRenderMesh(candidate.Mesh);
    candidate.Signature = signature;
    candidate.Valid = ok;

    InvalidateMerged();

    if (found == m_Records.end())
    {
        m_Records.emplace(&face, std::move(candidate));
        m_Order.push_back(&face);
    }
    else if (ok)
    {
        found->second = std::move(candidate);
    }
    else
    {
        // 失败时保留旧网格数据，但标记为不可用于当前几何状态；状态仍反映
        // 本次构建失败的原因，便于调用方区分裁剪失败与空面。
        found->second.Valid = false;
        found->second.Mesh.Status = candidate.Mesh.Status;
    }

    m_Done = ok;
    return ok;
}

void BpxIncrementalMesh::Clear() noexcept
{
    m_Records.clear();
    m_Order.clear();
    m_Done = false;
}

bool BpxIncrementalMesh::IsDone() const noexcept { return m_Done; }
std::size_t BpxIncrementalMesh::FaceCount() const noexcept { return m_Order.size(); }

std::size_t BpxIncrementalMesh::TriangleCount() const noexcept
{
    std::size_t count = 0;
    for (const BpxTpFace* face : m_Order)
    {
        const auto it = m_Records.find(face);
        if (it != m_Records.end() && it->second.Valid)
            count += it->second.Mesh.TriangleCount();
    }
    return count;
}

const BpxFaceMesh* BpxIncrementalMesh::FindFaceMesh(BpxId faceId) const noexcept
{
    const BpxFaceMesh* result = nullptr;
    for (const auto& entry : m_Records)
    {
        if (entry.first && entry.first->Id() == faceId && entry.second.Valid)
        {
            if (result) return nullptr; // 不同 Storage 中 FaceId 冲突时拒绝歧义查询。
            result = &entry.second.Mesh;
        }
    }
    return result;
}

const BpxFaceMesh& BpxIncrementalMesh::FaceMeshAt(std::size_t index) const
{
    const BpxTpFace* face = m_Order.at(index);
    return m_Records.at(face).Mesh;
}

bool BpxIncrementalMesh::FaceSignature::Equals(
    const FaceSignature& other) const noexcept
{
    if (LinearDeflection != other.LinearDeflection ||
        AngularDeflection != other.AngularDeflection ||
        Items.size() != other.Items.size())
        return false;
    for (std::size_t i = 0; i < Items.size(); ++i)
    {
        if (Items[i].Object != other.Items[i].Object ||
            Items[i].Data != other.Items[i].Data)
            return false;
    }
    return true;
}

BpxIncrementalMesh::FaceSignature
BpxIncrementalMesh::MakeSignature(const BpxTpFace& face) const
{
    FaceSignature signature;
    signature.LinearDeflection = m_LinearDeflection;
    signature.AngularDeflection = m_AngularDeflection;

    auto add = [&signature](const void* object, std::uint64_t data = 0)
    {
        signature.Items.push_back(SignatureItem{object, data});
    };

    add(&face, static_cast<std::uint64_t>(face.Orientation()));
    add(&face.Surface());
    add(&face.OuterWire(),
        static_cast<std::uint64_t>(face.OuterWire().Orientation()));
    add(nullptr, static_cast<std::uint64_t>(face.OuterWire().CoEdgeCount()));

    const auto addWire = [&](const BpxTpWire& wire)
    {
        add(&wire, static_cast<std::uint64_t>(wire.Orientation()));
        add(nullptr, static_cast<std::uint64_t>(wire.CoEdgeCount()));
        for (std::size_t i = 0; i < wire.CoEdgeCount(); ++i)
        {
            const BpxTpCoEdge& co = wire.GetCoEdge(i);
            const BpxTpEdge& edge = co.GetEdge();
            add(&co, static_cast<std::uint64_t>(co.Orientation()));
            add(&edge, static_cast<std::uint64_t>(edge.Orientation()));
            add(&edge.StartVertex());
            add(&edge.EndVertex());
            add(&edge.Curve());
            add(nullptr, static_cast<std::uint64_t>(
                std::hash<double>{}(edge.FirstParameter())));
            add(nullptr, static_cast<std::uint64_t>(
                std::hash<double>{}(edge.LastParameter())));
        }
    };

    addWire(face.OuterWire());
    add(nullptr, static_cast<std::uint64_t>(face.InnerWireCount()));
    for (std::size_t i = 0; i < face.InnerWireCount(); ++i)
        addWire(face.GetInnerWire(i));

    return signature;
}

bool BpxIncrementalMesh::BuildFaceMesh(const BpxTpFace& face,
                                      double linearDeflection,
                                      double angularDeflection,
                                      BpxFaceMesh& mesh) const
{
    mesh.Nodes.clear();
    mesh.Triangles.clear();
    mesh.Status = BpxMeshStatus::Empty;

    const auto* cylinder =
        dynamic_cast<const BpxCylinderSurface*>(&face.Surface());
    const bool analyticTrim = face.Surface().IsPlanar() || cylinder != nullptr;

    bpx::mesh::BpxFaceMeshOptions options;
    options.LinearDeflection = linearDeflection;
    options.AngularDeflection = angularDeflection;
    options.SegmentsPerEdge = static_cast<int>(m_SegmentsPerEdge);
    // 壳网格口径：共享边只按规范采样分段，禁止单面自行在直边上插点，
    // 否则相邻面拿到的分段数不同，接缝处出现 T-junction。
    options.AllowBoundaryRefine = false;

    // 单面网格化统一走 Mesh 层流水线（环准备 → 路径派发 → 细化 → 收尾），
    // 保证与壳网格、接缝校验使用同一套采样与裁剪口径。
    bpx::mesh::BpxEdgeSampler sampler(linearDeflection, angularDeflection);
    const BpxMesh built = bpx::mesh::BuildFaceMesh(face, options, sampler);

    if (built.Status() != BpxMeshStatus::Ok || built.Triangles().empty())
    {
        mesh.Status = built.Status() == BpxMeshStatus::Ok
                          ? BpxMeshStatus::Empty
                          : built.Status();

        // 平面/圆柱面的失败要如实上报（例如边界偏离平面）；
        // 其余曲面退回名义参数域兜底网格，状态由兜底实现给出。
        if (analyticTrim)
            return false;

        if (analyticTrim)
            return false;

        return bpx::mesh::detail::BuildParametricFallback(
            face, linearDeflection, mesh);
    }

    mesh.Nodes.reserve(built.Nodes().size());
    for (const BpxMeshNode& node : built.Nodes())
        mesh.Nodes.push_back(node.Point());

    mesh.Triangles = built.Triangles();
    mesh.Status = built.Status();

    // 平面/圆柱面的裁剪是强制执行的，状态沿用流水线结果；其余曲面由参数域
    // 采样得到，未沿裁剪环强制贴合，按“未强制裁剪”口径上报，供调用方区分。
    if (!analyticTrim)
        mesh.Status = BpxMeshStatus::UntrimmedFallback;

    return true;
}
