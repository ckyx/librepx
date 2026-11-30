#include "BpxMeshSeamRegistry.h"

#include "BpxMeshSampling.h"
#include "BpxMeshTypes.h"
#include "BpxTpCoEdge.h"
#include "BpxTpEdge.h"
#include "BpxTpFace.h"
#include "BpxTpShell.h"
#include "BpxTpWire.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <sstream>
#include <utility>
#include <vector>

namespace bpx::mesh
{
namespace
{
constexpr double kPointMatch = 1e-9;

double Distance(const BpxPoint3d& a, const BpxPoint3d& b)
{
    return a.Distance2(b);
}

struct SegmentKey
{
    std::size_t A = 0;
    std::size_t B = 0;

    bool operator<(const SegmentKey& other) const noexcept
    {
        if (A != other.A)
            return A < other.A;
        return B < other.B;
    }

    bool operator==(const SegmentKey& other) const noexcept
    {
        return A == other.A && B == other.B;
    }
};

/// 把面网格上一条边界段映射为规范采样点下标对；任一端点不落在该边上则返回 false
bool AttributeSegment(const BpxMesh& mesh,
                      const BpxMeshEdge& segment,
                      const std::vector<BpxPoint3d>& samples,
                      SegmentKey& key)
{
    if (segment.A >= mesh.Nodes().size() || segment.B >= mesh.Nodes().size())
        return false;

    const auto Match = [&samples](const BpxPoint3d& point,
                                  std::size_t& index) -> bool
    {
        for (std::size_t i = 0; i < samples.size(); ++i)
        {
            if (Distance(point, samples[i]) <= kPointMatch)
            {
                index = i;
                return true;
            }
        }

        return false;
    };

    std::size_t first = 0;
    std::size_t second = 0;

    if (!Match(mesh.Nodes()[segment.A].Point(), first))
        return false;

    if (!Match(mesh.Nodes()[segment.B].Point(), second))
        return false;

    if (first == second)
        return false;

    key.A = std::min(first, second);
    key.B = std::max(first, second);
    return true;
}
}  // namespace

std::string BpxSeamReport::ToString() const
{
    if (Issues.empty())
        return "valid";

    std::ostringstream stream;

    for (std::size_t i = 0; i < Issues.size(); ++i)
    {
        if (i != 0)
            stream << "; ";

        stream << "edge#" << Issues[i].EdgeId << ": " << Issues[i].Message;
    }

    return stream.str();
}

void BpxSeamRegistry::AddWire(const BpxTpFace& face, const BpxTpWire& wire)
{
    for (std::size_t i = 0; i < wire.CoEdgeCount(); ++i)
    {
        const BpxTpCoEdge& coEdge = wire.GetCoEdge(i);
        m_Uses[&coEdge.GetEdge()].push_back(Use{&face, &coEdge});
    }
}

void BpxSeamRegistry::Build(const BpxTpShell& shell)
{
    std::vector<const BpxTpFace*> faces;
    faces.reserve(shell.FaceCount());

    for (std::size_t i = 0; i < shell.FaceCount(); ++i)
        faces.push_back(&shell.GetFace(i));

    Build(faces);
}

void BpxSeamRegistry::Build(const std::vector<const BpxTpFace*>& faces)
{
    m_Uses.clear();
    m_Shared.clear();

    for (const BpxTpFace* face : faces)
    {
        if (face == nullptr)
            continue;

        AddWire(*face, face->OuterWire());

        for (std::size_t i = 0; i < face->InnerWireCount(); ++i)
            AddWire(*face, face->GetInnerWire(i));
    }

    for (const auto& entry : m_Uses)
    {
        std::vector<const BpxTpFace*> distinct;

        for (const Use& use : entry.second)
        {
            if (std::find(distinct.begin(), distinct.end(), use.Face) ==
                distinct.end())
            {
                distinct.push_back(use.Face);
            }
        }

        if (distinct.size() >= 2)
            m_Shared.push_back(entry.first);
    }

    std::sort(m_Shared.begin(), m_Shared.end(),
              [](const BpxTpEdge* lhs, const BpxTpEdge* rhs)
              {
                  return lhs->Id() < rhs->Id();
              });
}

BpxSeamReport BpxSeamRegistry::Validate(BpxEdgeSampler& sampler) const
{
    BpxSeamReport report;
    report.SharedEdgeCount = m_Shared.size();

    for (const BpxTpEdge* edge : m_Shared)
    {
        const auto found = m_Uses.find(edge);

        if (found == m_Uses.end() || found->second.size() < 2)
            continue;

        std::vector<std::vector<BpxPoint3d>> samples;
        samples.reserve(found->second.size());

        bool failed = false;

        for (const Use& use : found->second)
        {
            std::vector<BpxPoint3d> points;
            BpxMeshStatus status = BpxMeshStatus::Ok;

            if (!sampler.Sample(*use.CoEdge, points, &status) ||
                points.size() < 2)
            {
                BpxSeamIssue issue;
                issue.Edge = edge;
                issue.EdgeId = edge->Id();
                issue.Message = std::string("共享边采样失败: ") +
                                BpxMeshStatusName(status);
                report.Issues.push_back(std::move(issue));
                failed = true;
                break;
            }

            samples.push_back(std::move(points));
        }

        if (failed)
            continue;

        const std::vector<BpxPoint3d>& reference = samples.front();

        for (std::size_t i = 1; i < samples.size(); ++i)
        {
            if (samples[i].size() != reference.size())
            {
                BpxSeamIssue issue;
                issue.Edge = edge;
                issue.EdgeId = edge->Id();
                issue.Message = "共享边两侧采样点数不一致";
                report.Issues.push_back(std::move(issue));
                continue;
            }

            bool forward = true;
            bool reversed = true;

            for (std::size_t k = 0; k < reference.size(); ++k)
            {
                if (Distance(reference[k], samples[i][k]) > kPointMatch)
                    forward = false;

                if (Distance(reference[k],
                             samples[i][reference.size() - 1 - k]) > kPointMatch)
                {
                    reversed = false;
                }

                if (!forward && !reversed)
                    break;
            }

            if (!forward && !reversed)
            {
                BpxSeamIssue issue;
                issue.Edge = edge;
                issue.EdgeId = edge->Id();
                issue.Message = "共享边两侧采样点不重合";
                report.Issues.push_back(std::move(issue));
            }
        }
    }

    return report;
}

BpxSeamReport BpxSeamRegistry::ValidateMeshes(
    BpxEdgeSampler& sampler,
    double linearDeflection,
    const std::unordered_map<const BpxTpFace*, const BpxMesh*>& meshes) const
{
    (void)linearDeflection;

    BpxSeamReport report;
    report.SharedEdgeCount = m_Shared.size();

    for (const BpxTpEdge* edge : m_Shared)
    {
        const auto found = m_Uses.find(edge);

        if (found == m_Uses.end() || found->second.size() < 2)
            continue;

        BpxMeshStatus status = BpxMeshStatus::Ok;
        const BpxEdgeSamples* canonical = sampler.EnsureSamples(*edge, &status);

        if (canonical == nullptr || canonical->Points.size() < 2)
        {
            BpxSeamIssue issue;
            issue.Edge = edge;
            issue.EdgeId = edge->Id();
            issue.Message = std::string("共享边规范采样不可用: ") +
                            BpxMeshStatusName(status);
            report.Issues.push_back(std::move(issue));
            continue;
        }

        struct FaceSegments
        {
            const BpxTpFace* Face = nullptr;
            std::vector<SegmentKey> Segments;
        };

        std::vector<FaceSegments> perFace;

        // 规范采样点里，落在相邻两点连线上的点不构成独立分段：条带/结构化
        // 网格把它折进一条边是合法等价划分。先算出"冗余点"与它们各自的
        // 弦端点，再把两侧的分段键归一到弦端点后比较，避免同一几何被两种
        // 等价划分判成不一致。
        const std::size_t sampleCount = canonical->Points.size();
        std::vector<char> redundant(sampleCount, 0);
        std::vector<std::size_t> floorAnchor(sampleCount, 0);
        std::vector<std::size_t> ceilAnchor(sampleCount, 0);

        {
            BpxPoint3d low = canonical->Points.front();
            BpxPoint3d high = low;

            for (const BpxPoint3d& point : canonical->Points)
            {
                low = BpxPoint3d(std::min(low.X(), point.X()),
                                 std::min(low.Y(), point.Y()),
                                 std::min(low.Z(), point.Z()));
                high = BpxPoint3d(std::max(high.X(), point.X()),
                                  std::max(high.Y(), point.Y()),
                                  std::max(high.Z(), point.Z()));
            }

            const double diagonal = Distance(low, high);
            const double tolerance = 1e-6 * (diagonal > 0.0 ? diagonal : 1.0);

            for (std::size_t i = 1; i + 1 < sampleCount; ++i)
            {
                const BpxPoint3d& pa = canonical->Points[i - 1];
                const BpxPoint3d& pb = canonical->Points[i];
                const BpxPoint3d& pc = canonical->Points[i + 1];

                const BpxVector3d span(pc.X() - pa.X(), pc.Y() - pa.Y(),
                                       pc.Z() - pa.Z());
                const double length2 = span.X() * span.X() +
                                       span.Y() * span.Y() +
                                       span.Z() * span.Z();

                if (!(length2 > 0.0))
                    continue;

                const double t = std::max(
                    0.0,
                    std::min(1.0,
                             ((pb.X() - pa.X()) * span.X() +
                              (pb.Y() - pa.Y()) * span.Y() +
                              (pb.Z() - pa.Z()) * span.Z()) /
                                 length2));
                const BpxPoint3d closest(pa.X() + span.X() * t,
                                         pa.Y() + span.Y() * t,
                                         pa.Z() + span.Z() * t);

                redundant[i] = Distance(pb, closest) <= tolerance ? 1 : 0;
            }

            std::size_t anchor = 0;

            for (std::size_t i = 0; i < sampleCount; ++i)
            {
                if (!redundant[i])
                    anchor = i;

                floorAnchor[i] = anchor;
            }

            anchor = sampleCount - 1;

            for (std::size_t i = sampleCount; i-- > 0;)
            {
                if (!redundant[i])
                    anchor = i;

                ceilAnchor[i] = anchor;
            }
        }

        for (const Use& use : found->second)
        {
            const auto mesh = meshes.find(use.Face);

            if (mesh == meshes.end() || mesh->second == nullptr)
                continue;

            std::vector<SegmentKey> keys;

            for (const BpxMeshEdge& segment : mesh->second->Boundary())
            {
                SegmentKey raw;

                if (!AttributeSegment(*mesh->second, segment,
                                      canonical->Points, raw))
                {
                    continue;
                }

                SegmentKey key;
                key.A = floorAnchor[raw.A];
                key.B = ceilAnchor[raw.B];

                if (key.A == key.B)
                    continue;

                keys.push_back(key);
            }

            std::sort(keys.begin(), keys.end());
            keys.erase(std::unique(keys.begin(), keys.end()), keys.end());

            std::size_t existing = perFace.size();

            for (std::size_t i = 0; i < perFace.size(); ++i)
            {
                if (perFace[i].Face == use.Face)
                {
                    existing = i;
                    break;
                }
            }

            if (existing == perFace.size())
                perFace.push_back(FaceSegments{use.Face, std::move(keys)});
        }
        for (std::size_t i = 0; i < perFace.size(); ++i)
        {
            for (std::size_t j = i + 1; j < perFace.size(); ++j)
            {
                if (perFace[i].Segments.size() != perFace[j].Segments.size())
                {
                    BpxSeamIssue issue;
                    issue.Edge = edge;
                    issue.EdgeId = edge->Id();
                    issue.Message =
                        "共享边分段数不一致（面 " +
                        std::to_string(perFace[i].Face->Id()) + ": " +
                        std::to_string(perFace[i].Segments.size()) + "，面 " +
                        std::to_string(perFace[j].Face->Id()) + ": " +
                        std::to_string(perFace[j].Segments.size()) + "）";
                    report.Issues.push_back(std::move(issue));
                    continue;
                }

                for (const SegmentKey& key : perFace[i].Segments)
                {
                    if (std::find(perFace[j].Segments.begin(),
                                  perFace[j].Segments.end(),
                                  key) == perFace[j].Segments.end())
                    {
                        BpxSeamIssue issue;
                        issue.Edge = edge;
                        issue.EdgeId = edge->Id();
                        issue.Message = "共享边两侧的分段边界不一致";
                        report.Issues.push_back(std::move(issue));
                        break;
                    }
                }
            }
        }
    }

    return report;
}
}  // namespace bpx::mesh
