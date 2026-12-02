#include "BpxIncrementalMesh.h"

#include "BpxCylinderSurface.h"
#include "BpxTopologyOps.h"
#include "BpxMeshRobust.h"
#include "BpxFaceMesher.h"
#include "BpxMeshDomain.h"
#include "BpxMesh.h"
#include "BpxMesh.h"
#include "BpxMeshSampling.h"
#include "BpxFaceMeshBuilder.h"
#include "BpxTriangulationOps.h"
#include "BpxMesh.h"
#include "BpxPlaneSurface.h"
#include "BpxTpCoEdge.h"
#include "BpxTpEdge.h"
#include "BpxTpFace.h"
#include "BpxTpVertex.h"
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
#include "BpxNs.h"

namespace BpxNsMesh
{

std::size_t BpxFaceMesh::NodeCount() const noexcept { return Nodes.size(); }
std::size_t BpxFaceMesh::TriangleCount() const noexcept { return Triangles.size(); }
bool BpxFaceMesh::IsEmpty() const noexcept { return Triangles.empty(); }

BpxMesh BpxIncrementalMesh::MakeRenderMesh(const BpxFaceMesh& mesh)
{
    BpxMesh result;
    result.AssignNodes(mesh.Nodes);
    result.Triangles() = mesh.Triangles;
    result.SetStatus(mesh.Status);
    BpxNsMeshDetail::BuildBoundaryEdges(result);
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
        : BpxNsMesh::MergeFaceMeshesWelded(meshes, kWeldSnap);
    m_MergedValid = true;
    return m_Merged;
}

BpxNsMesh::BpxSeamReport BpxIncrementalMesh::ValidateSeams() const
{
    BpxNsMesh::BpxSeamRegistry registry;
    registry.Build(m_Order);

    BpxNsMesh::BpxEdgeSampler sampler(m_LinearDeflection, m_AngularDeflection);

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
    BpxNsMeshDetail::ValidateDeflection(
        m_LinearDeflection, "linear deflection");
    BpxNsMeshDetail::ValidateDeflection(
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
    BpxNsMeshDetail::ValidateDeflection(value, "linear deflection");
    if (value == m_LinearDeflection) return;
    m_LinearDeflection = value;
    for (auto& entry : m_Records) entry.second.Valid = false;
    m_Done = false;
    InvalidateMerged();
}

void BpxIncrementalMesh::SetAngularDeflection(double value)
{
    BpxNsMeshDetail::ValidateDeflection(value, "angular deflection");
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

    // 整件尺度先算一次：目标元件边长 = max(4 倍弦高容差, 5% 整件对角线)。
    // 每张面各自按自己的包围盒取尺度，大面会只剩几个大三角、小面又密得发黑，
    // 跨面密度对不上——整件网格必须共用同一个元件尺寸。
    m_TargetEdge = 0.0;
    {
        bool first = true;
        double lo[3] = {0.0, 0.0, 0.0};
        double hi[3] = {0.0, 0.0, 0.0};

        const auto addPoint = [&](const BpxPoint3d& point)
        {
            const double xyz[3] = {point.X(), point.Y(), point.Z()};

            for (int k = 0; k < 3; ++k)
            {
                lo[k] = first ? xyz[k] : std::min(lo[k], xyz[k]);
                hi[k] = first ? xyz[k] : std::max(hi[k], xyz[k]);
            }

            first = false;
        };

        const auto addWire = [&](const BpxTpWire& wire)
        {
            for (std::size_t i = 0; i < wire.CoEdgeCount(); ++i)
            {
                const BpxTpEdge& edge = wire.GetCoEdge(i).GetEdge();
                addPoint(edge.StartVertex().Point());
                addPoint(edge.EndVertex().Point());
            }
        };

        for (std::size_t i = 0; i < shell.FaceCount(); ++i)
        {
            const BpxTpFace& face = shell.GetFace(i);
            addWire(face.OuterWire());

            for (std::size_t w = 0; w < face.InnerWireCount(); ++w)
                addWire(face.GetInnerWire(w));
        }

        if (!first)
        {
            const double dx = hi[0] - lo[0];
            const double dy = hi[1] - lo[1];
            const double dz = hi[2] - lo[2];

            m_TargetEdge = std::max(4.0 * m_LinearDeflection,
                                    0.05 * std::sqrt(dx * dx + dy * dy + dz * dz));
        }
    }

    // 边界加密表：只有"两侧面都不是平面"的边按元件尺寸分段。
    // 裁剪环上的长直边原本只有两个端点（直线判据把整条共线边塌成 2 点），
    // 孔/缝两侧的点因此相距上百毫米，内部撒点再多也只能连出细长条。平面
    // 被排除在外：平面上加密会破坏"矩形面两三角"的既有契约。
    m_EdgeRefineSet.clear();

    {
        std::unordered_map<const BpxTpEdge*, std::pair<int, bool>> usage;

        for (std::size_t i = 0; i < shell.FaceCount(); ++i)
        {
            const BpxTpFace& face = shell.GetFace(i);
            const bool curved = !face.Surface().IsPlanar();

            const auto note = [&](const BpxTpWire& wire)
            {
                for (std::size_t k = 0; k < wire.CoEdgeCount(); ++k)
                {
                    const BpxTpEdge& edge = wire.GetCoEdge(k).GetEdge();
                    auto& slot = usage[&edge];
                    ++slot.first;
                    slot.second = slot.second || !curved;
                }
            };

            note(face.OuterWire());

            for (std::size_t w = 0; w < face.InnerWireCount(); ++w)
                note(face.GetInnerWire(w));
        }

        for (const auto& entry : usage)
        {
            if (entry.second.first >= 1 && !entry.second.second)
                m_EdgeRefineSet.insert(entry.first);
        }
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
        face, m_LinearDeflection, m_AngularDeflection, candidate.Mesh,
        candidate.Timing);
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

const BpxNsMesh::BpxMeshTiming&
BpxIncrementalMesh::FaceTimingAt(std::size_t index) const
{
    const BpxTpFace* face = m_Order.at(index);
    return m_Records.at(face).Timing;
}

BpxNsMesh::BpxMeshTiming BpxIncrementalMesh::TotalTiming() const
{
    BpxNsMesh::BpxMeshTiming total;
    for (const BpxTpFace* face : m_Order)
    {
        const auto it = m_Records.find(face);
        if (it == m_Records.end())
            continue;

        const BpxNsMesh::BpxMeshTiming& one = it->second.Timing;
        total.Ring += one.Ring;
        total.Factory += one.Factory;
        total.Repair += one.Repair;
        total.Smooth += one.Smooth;
        total.Refine += one.Refine;
        total.Finalize += one.Finalize;
        total.Total += one.Total;
    }
    return total;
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
                                      BpxFaceMesh& mesh,
                                      BpxNsMesh::BpxMeshTiming& timing) const
{
    mesh.Nodes.clear();
    mesh.Triangles.clear();
    mesh.Status = BpxMeshStatus::Empty;
    timing = BpxNsMesh::BpxMeshTiming();

    const auto* cylinder =
        dynamic_cast<const BpxCylinderSurface*>(&face.Surface());
    const bool analyticTrim = face.Surface().IsPlanar() || cylinder != nullptr;

    BpxNsMesh::BpxMeshOptions options;
    options.LinearDeflection = linearDeflection;
    options.AngularDeflection = angularDeflection;
    options.SegmentsPerEdge = static_cast<int>(m_SegmentsPerEdge);
    // 壳网格口径：共享边只按规范采样分段，禁止单面自行在直边上插点，
    // 否则相邻面拿到的分段数不同，接缝处出现 T-junction。
    options.AllowBoundaryRefine = false;
    options.TargetEdgeLength = m_TargetEdge;
    options.EdgeRefineSet = &m_EdgeRefineSet;
    options.EdgeSegmentLength = m_TargetEdge;

    // 单面网格化统一走 Mesh 层流水线（环准备 → 路径派发 → 细化 → 收尾），
    // 保证与壳网格、接缝校验使用同一套采样与裁剪口径。
    BpxNsMesh::BpxEdgeSampler sampler(linearDeflection, angularDeflection);
    const BpxMesh built = BpxNsMesh::BuildFaceMesh(face, options, sampler, &timing);

    if (built.Status() != BpxMeshStatus::Ok || built.Triangles().empty())
    {
        mesh.Status = built.Status() == BpxMeshStatus::Ok
                          ? BpxMeshStatus::Empty
                          : built.Status();

        // 平面/圆柱面的失败要如实上报（例如边界偏离平面）；
        // 其余曲面退回名义参数域兜底网格，状态由兜底实现给出。
        if (analyticTrim)
            return false;

        return BpxNsMeshDetail::BuildParametricFallback(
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
namespace
{
BpxVector3d GeometricNormal(const BpxPoint3d& a,
                            const BpxPoint3d& b,
                            const BpxPoint3d& c)
{
    const BpxVector3d ab = BpxNsMeshDetail::Difference(b, a);
    const BpxVector3d ac = BpxNsMeshDetail::Difference(c, a);
    return BpxNsMeshDetail::Cross(ab, ac);
}

BpxVector3d TriangleNormal(const BpxMesh& mesh,
                           const BpxMeshTriangle& triangle)
{
    if (triangle.A >= mesh.Nodes().size() ||
        triangle.B >= mesh.Nodes().size() ||
        triangle.C >= mesh.Nodes().size())
    {
        return BpxVector3d(0.0, 0.0, 0.0);
    }

    return GeometricNormal(mesh.Nodes()[triangle.A].Point(),
                           mesh.Nodes()[triangle.B].Point(),
                           mesh.Nodes()[triangle.C].Point())
        .Normalized();
}

BpxMeshStatus MergeStatus(const std::vector<const BpxMesh*>& faces)
{
    bool hasTriangles = false;

    for (const BpxMesh* face : faces)
    {
        if (face == nullptr || face->Triangles().empty())
            continue;

        hasTriangles = true;

        if (face->Status() != BpxMeshStatus::Ok &&
            face->Status() != BpxMeshStatus::Empty)
        {
            return face->Status();
        }
    }

    return hasTriangles ? BpxMeshStatus::Ok : BpxMeshStatus::Empty;
}

BpxVector3d SourceCornerNormal(const BpxMesh& source,
                               std::size_t triangleIndex,
                               const BpxMeshTriangle& triangle,
                               int corner)
{
    if (source.HasCornerNormals())
        return source.CornerNormals()[triangleIndex * 3 + corner].Vector();

    if (source.HasNodeNormals())
    {
        const std::uint32_t node = corner == 0
                                       ? triangle.A
                                       : (corner == 1 ? triangle.B : triangle.C);
        return source.Normals()[node].Vector();
    }

    return TriangleNormal(source, triangle);
}
}  // namespace

BpxMesh MergeFaceMeshes(const std::vector<const BpxMesh*>& faces)
{
    BpxMesh merged;

    for (const BpxMesh* face : faces)
    {
        if (face == nullptr || face->Triangles().empty())
            continue;

        const std::uint32_t offset =
            static_cast<std::uint32_t>(merged.Nodes().size());
        const bool hasNormals = face->HasNodeNormals();

        for (std::size_t i = 0; i < face->Nodes().size(); ++i)
        {
            merged.Nodes().push_back(face->Nodes()[i]);
            merged.Normals().push_back(
                hasNormals ? face->Normals()[i] : BpxMeshNormal());
        }

        for (const BpxMeshTriangle& triangle : face->Triangles())
        {
            merged.Triangles().push_back(BpxMeshTriangle{
                triangle.A + offset, triangle.B + offset,
                triangle.C + offset});
        }
    }

    if (merged.Triangles().empty())
    {
        merged.SetStatus(BpxMeshStatus::Empty);
        return merged;
    }

    // 缺逐节点法向的面用三角形几何法向补齐；有法向的统一归一到单位长度
    std::vector<BpxVector3d> accumulator(merged.Nodes().size(),
                                         BpxVector3d(0.0, 0.0, 0.0));

    for (const BpxMeshTriangle& triangle : merged.Triangles())
    {
        const BpxVector3d normal = TriangleNormal(merged, triangle);

        const std::uint32_t corners[3] = {triangle.A, triangle.B, triangle.C};

        for (std::uint32_t node : corners)
        {
            if (node < accumulator.size())
            {
                const BpxVector3d sum = accumulator[node];
                accumulator[node] = BpxVector3d(sum.X() + normal.X(),
                                                sum.Y() + normal.Y(),
                                                sum.Z() + normal.Z());
            }
        }
    }

    for (std::size_t i = 0; i < merged.Nodes().size(); ++i)
    {
        BpxVector3d normal = merged.Normals()[i].Vector();
        double length = normal.Length();

        if (!(std::isfinite(length) && length > 1e-12))
        {
            normal = accumulator[i];
            length = normal.Length();
        }

        merged.Normals()[i] =
            (std::isfinite(length) && length > 1e-12)
                ? BpxMeshNormal(normal * (1.0 / length))
                : BpxMeshNormal(BpxVector3d(0.0, 0.0, 1.0));
    }

    merged.SetStatus(MergeStatus(faces));
    return merged;
}

BpxMesh MergeFaceMeshesWelded(const std::vector<const BpxMesh*>& faces,
                              double snap)
{
    BpxMesh merged;

    BpxNodeTable table(snap);
    std::vector<BpxMeshNormal> cornerNormals;

    for (const BpxMesh* face : faces)
    {
        if (face == nullptr || face->Triangles().empty())
            continue;

        std::vector<std::uint32_t> remap(face->Nodes().size());

        for (std::size_t i = 0; i < face->Nodes().size(); ++i)
            remap[i] = table.InsertOrFind(face->Nodes()[i].Point());

        for (std::size_t t = 0; t < face->Triangles().size(); ++t)
        {
            const BpxMeshTriangle& triangle = face->Triangles()[t];

            merged.Triangles().push_back(BpxMeshTriangle{
                remap[triangle.A], remap[triangle.B], remap[triangle.C]});

            for (int corner = 0; corner < 3; ++corner)
            {
                cornerNormals.push_back(BpxMeshNormal(
                    SourceCornerNormal(*face, t, triangle, corner)));
            }
        }
    }

    if (merged.Triangles().empty())
    {
        merged.SetStatus(BpxMeshStatus::Empty);
        return merged;
    }

    merged.Nodes().reserve(table.Size());

    for (std::size_t i = 0; i < table.Size(); ++i)
    {
        merged.Nodes().push_back(
            BpxMeshNode(table.Point(static_cast<std::uint32_t>(i))));
    }

    merged.Normals().clear();
    merged.CornerNormals() = std::move(cornerNormals);
    merged.SetStatus(MergeStatus(faces));
    return merged;
}
}  // namespace BpxNsMesh

