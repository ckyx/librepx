/**
 * @file  BpxShapeCheckAlgo.cpp
 * @brief BpxShapeCheckAlgo 的实现（只读邻接扫描 + 顶点 link 环检查）
 */
#include "BpxShapeCheckAlgo.h"

#include "BpxTpCoEdge.h"
#include "BpxTpEdge.h"
#include "BpxTpFace.h"
#include "BpxTpVertex.h"
#include "BpxTpWire.h"

#include <sstream>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include "BpxNs.h"

namespace BpxNsAlgorithms
{

namespace
{
const char* CodeName(BpxShapeCheckCode code) noexcept
{
    switch (code)
    {
    case BpxShapeCheckCode::EmptyShell:              return "EmptyShell";
    case BpxShapeCheckCode::WireNotClosed:           return "WireNotClosed";
    case BpxShapeCheckCode::WireNotConnected:        return "WireNotConnected";
    case BpxShapeCheckCode::OpenEdge:                return "OpenEdge";
    case BpxShapeCheckCode::NonManifoldEdge:         return "NonManifoldEdge";
    case BpxShapeCheckCode::EdgeReusedBySameFace:    return "EdgeReusedBySameFace";
    case BpxShapeCheckCode::EdgeOrientationMismatch: return "EdgeOrientationMismatch";
    case BpxShapeCheckCode::CollapsedEdge:           return "CollapsedEdge";
    case BpxShapeCheckCode::NonManifoldVertex:       return "NonManifoldVertex";
    }

    return "Unknown";
}

/// 一条边在一次面-线框遍历中的使用记录
struct EdgeUse
{
    const BpxTpCoEdge* coEdge = nullptr;
    const BpxTpFace* face = nullptr;
};

/// 顶点周围的 link 图：节点是边，邻接来自面角
using LinkMap = std::unordered_map<const BpxTpEdge*,
                                   std::unordered_set<const BpxTpEdge*>>;

/// 一条 CoEdge 在叠加边方向和面方向后，是否沿 Edge.Start→End 方向遍历。
/// 对闭合边也成立，不能靠起止顶点判方向（闭合边两端是同一个顶点）。
bool TraversesForward(const EdgeUse& use)
{
    // CoEdge Forward 本身就走 Edge.Start→End；边对象自身的 Orientation
    // 不影响 CoEdge 的遍历方向（CoEdge 的方向标记是独立语义）。
    const bool alongEdge =
        use.coEdge->Orientation() == BpxOrientation::Forward;
    const bool faceReversed =
        use.face->Orientation() == BpxOrientation::Reversed;
    return alongEdge != faceReversed;
}

/// 检查一条线框：连通 + 闭合；合法时把面角写进顶点 link 图
void CheckWire(const BpxTpWire& wire,
               const BpxTpFace& face,
               BpxShapeCheckReport& report,
               std::unordered_set<const BpxTpWire*>& checkedWires,
               std::unordered_map<const BpxTpVertex*, LinkMap>& vertexLinks)
{
    const double tolerance = face.Tolerance().linear;
    const std::size_t count = wire.CoEdgeCount();

    bool connected = count > 0;
    for (std::size_t i = 0; i < count; ++i)
    {
        const BpxTpCoEdge& current = wire.GetCoEdge(i);
        const BpxTpCoEdge& next = wire.GetCoEdge((i + 1) % count);

        if (!current.EndVertex().IsCoincident(next.StartVertex(), tolerance))
        {
            connected = false;
            break;
        }
    }

    const bool closed = connected && count > 0 &&
        wire.GetCoEdge(count - 1).EndVertex().IsCoincident(
            wire.GetCoEdge(0).StartVertex(), tolerance);

    if (checkedWires.insert(&wire).second)
    {
        if (!connected)
        {
            std::ostringstream message;
            message << "face " << face.Id()
                    << " wire " << wire.Id()
                    << " has adjacent CoEdges that are not connected within "
                    << tolerance;
            report.Add(BpxShapeCheckCode::WireNotConnected,
                       message.str(),
                       &wire);
        }
        else if (!closed)
        {
            std::ostringstream message;
            message << "face " << face.Id()
                    << " wire " << wire.Id()
                    << " is not closed within " << tolerance;
            report.Add(BpxShapeCheckCode::WireNotClosed,
                       message.str(),
                       &wire);
        }
    }

    if (!connected || !closed)
    {
        return;
    }

    // 每个顶点处，一条面的角连接前后两条边；把这条邻接写进 link 图。
    for (std::size_t i = 0; i < count; ++i)
    {
        const BpxTpCoEdge& current = wire.GetCoEdge(i);
        const BpxTpCoEdge& next = wire.GetCoEdge((i + 1) % count);

        const BpxTpVertex& vertex = current.EndVertex();
        const BpxTpEdge& edgeA = current.GetEdge();
        const BpxTpEdge& edgeB = next.GetEdge();

        if (&edgeA == &edgeB)
        {
            continue;
        }

        LinkMap& links = vertexLinks[&vertex];
        links[&edgeA].insert(&edgeB);
        links[&edgeB].insert(&edgeA);
    }
}

bool IsSingleCycle(const LinkMap& links)
{
    if (links.empty())
    {
        return false;
    }

    for (const auto& entry : links)
    {
        if (entry.second.size() != 2)
        {
            return false;
        }
    }

    // 3 个节点、每个度 2 且连通，即一个闭环；断开则说明是多个环（蝴蝶结）。
    std::unordered_set<const BpxTpEdge*> visited;
    std::vector<const BpxTpEdge*> stack;
    stack.push_back(links.begin()->first);

    while (!stack.empty())
    {
        const BpxTpEdge* edge = stack.back();
        stack.pop_back();

        if (!visited.insert(edge).second)
        {
            continue;
        }

        const auto it = links.find(edge);
        if (it == links.end())
        {
            continue;
        }

        for (const BpxTpEdge* neighbor : it->second)
        {
            if (visited.find(neighbor) == visited.end())
            {
                stack.push_back(neighbor);
            }
        }
    }

    return visited.size() == links.size();
}
}  // namespace

void BpxShapeCheckReport::Add(BpxShapeCheckCode code,
                              std::string message,
                              const BpxTpShape* entity)
{
    m_Issues.push_back(BpxShapeCheckIssue{code, std::move(message), entity});
}

void BpxShapeCheckReport::Merge(const BpxShapeCheckReport& other)
{
    m_Issues.insert(m_Issues.end(),
                    other.m_Issues.begin(),
                    other.m_Issues.end());
}

bool BpxShapeCheckReport::IsValid() const noexcept
{
    return m_Issues.empty();
}

bool BpxShapeCheckReport::Empty() const noexcept
{
    return m_Issues.empty();
}

std::size_t BpxShapeCheckReport::IssueCount() const noexcept
{
    return m_Issues.size();
}

bool BpxShapeCheckReport::Has(BpxShapeCheckCode code) const noexcept
{
    return Count(code) != 0;
}

std::size_t BpxShapeCheckReport::Count(BpxShapeCheckCode code) const noexcept
{
    std::size_t count = 0;
    for (const BpxShapeCheckIssue& issue : m_Issues)
    {
        if (issue.code == code)
        {
            ++count;
        }
    }

    return count;
}

const std::vector<BpxShapeCheckIssue>& BpxShapeCheckReport::Issues() const noexcept
{
    return m_Issues;
}

std::string BpxShapeCheckReport::ToString() const
{
    if (m_Issues.empty())
    {
        return "valid";
    }

    std::ostringstream text;
    for (std::size_t i = 0; i < m_Issues.size(); ++i)
    {
        if (i != 0)
        {
            text << '\n';
        }

        text << '[' << CodeName(m_Issues[i].code) << "] "
             << m_Issues[i].message;
    }

    return text.str();
}

BpxShapeCheckReport BpxShapeCheckAlgo::Check(const BpxTpShell& shell)
{
    BpxShapeCheckReport report;

    if (shell.IsEmpty())
    {
        report.Add(BpxShapeCheckCode::EmptyShell,
                   "shell has no faces",
                   &shell);
        return report;
    }

    std::unordered_map<const BpxTpEdge*, std::vector<EdgeUse>> edgeUses;
    std::unordered_set<const BpxTpWire*> checkedWires;
    std::unordered_set<const BpxTpVertex*> seamVertices;
    std::unordered_map<const BpxTpVertex*, LinkMap> vertexLinks;

    auto visitWire = [&](const BpxTpWire& wire, const BpxTpFace& face)
    {
        CheckWire(wire, face, report, checkedWires, vertexLinks);

        for (std::size_t i = 0; i < wire.CoEdgeCount(); ++i)
        {
            const BpxTpCoEdge& coEdge = wire.GetCoEdge(i);
            edgeUses[&coEdge.GetEdge()].push_back(EdgeUse{&coEdge, &face});
        }
    };

    for (std::size_t i = 0; i < shell.FaceCount(); ++i)
    {
        const BpxTpFace& face = shell.GetFace(i);

        visitWire(face.OuterWire(), face);

        for (std::size_t j = 0; j < face.InnerWireCount(); ++j)
        {
            visitWire(face.GetInnerWire(j), face);
        }
    }

    for (const auto& entry : edgeUses)
    {
        const BpxTpEdge& edge = *entry.first;
        const std::vector<EdgeUse>& uses = entry.second;

        if (uses.size() < 2)
        {
            std::ostringstream message;
            message << "edge " << edge.Id() << " is used by "
                    << uses.size() << " CoEdge(s); a closed shell needs 2";
            report.Add(BpxShapeCheckCode::OpenEdge, message.str(), &edge);
            continue;
        }

        if (uses.size() > 2)
        {
            std::ostringstream message;
            message << "edge " << edge.Id() << " is used by "
                    << uses.size() << " CoEdges";
            report.Add(BpxShapeCheckCode::NonManifoldEdge,
                       message.str(),
                       &edge);
            continue;
        }

        const EdgeUse& first = uses[0];
        const EdgeUse& second = uses[1];

        const bool sameFace = first.face == second.face;
        const bool oppositeDirections =
            first.coEdge->Orientation() != second.coEdge->Orientation();

        // 周期面缝边：同一个面在一条边上用两次、方向相反。
        // 缝边可以是开放的（圆柱侧面 u=0/2π 的竖边），不要求边闭合。
        const bool validSeam = sameFace && oppositeDirections;

        if (sameFace && !validSeam)
        {
            std::ostringstream message;
            message << "edge " << edge.Id() << " is used twice by face "
                    << first.face->Id();
            report.Add(BpxShapeCheckCode::EdgeReusedBySameFace,
                       message.str(),
                       &edge);
        }

        if (validSeam)
        {
            // 缝边的两个端点重合，link 图需要按“缝边两侧”拆分顶点；
            // 当前尚未实现拆分，先不把该顶点参与单环判定，避免误报。
            seamVertices.insert(&edge.StartVertex());
            seamVertices.insert(&edge.EndVertex());
        }

        // 同一几何边被两个面共享时，两个 CoEdge 在**边方向 + 面方向**叠加后
        // 必须反向遍历。不能用起止顶点判方向：闭合边的两端是同一个顶点。
        if (TraversesForward(first) ==
            TraversesForward(second))
        {
            std::ostringstream message;
            message << "edge " << edge.Id()
                    << " is traversed in the same direction by faces "
                    << first.face->Id() << " and " << second.face->Id();
            report.Add(BpxShapeCheckCode::EdgeOrientationMismatch,
                       message.str(),
                       &edge);
        }
    }

    // 塌缩边：两端是不同顶点对象，但距离已经落进容差。
    for (const auto& entry : edgeUses)
    {
        const BpxTpEdge& edge = *entry.first;
        const BpxTpVertex& start = edge.StartVertex();
        const BpxTpVertex& end = edge.EndVertex();

        if (&start == &end)
        {
            // 自环可能是周期面的缝边，当前模型尚不能表达，但不按塌缩处理。
            continue;
        }

        if (start.Point().Distance2(end.Point()) <= edge.Tolerance().linear)
        {
            std::ostringstream message;
            message << "edge " << edge.Id()
                    << " connects distinct vertices whose distance is within "
                    << edge.Tolerance().linear;
            report.Add(BpxShapeCheckCode::CollapsedEdge,
                       message.str(),
                       &edge);
        }
    }

    // 只有在边级结构全部合法时，顶点 link 才有意义；否则开放边会制造大量噪声。
    if (!report.IsValid())
    {
        return report;
    }

    for (const auto& entry : vertexLinks)
    {
        const BpxTpVertex& vertex = *entry.first;

        if (seamVertices.find(&vertex) != seamVertices.end())
        {
            continue;
        }

        if (!IsSingleCycle(entry.second))
        {
            std::ostringstream message;
            message << "vertex " << vertex.Id()
                    << " has " << entry.second.size()
                    << " incident edge(s) whose face corners do not form a "
                       "single cycle";
            report.Add(BpxShapeCheckCode::NonManifoldVertex,
                       message.str(),
                       &vertex);
        }
    }

    return report;
}

BpxShapeCheckReport BpxShapeCheckAlgo::Check(const BpxTpSolid& solid)
{
    BpxShapeCheckReport report = Check(solid.OuterShell());

    for (std::size_t i = 0; i < solid.InnerShellCount(); ++i)
    {
        report.Merge(Check(solid.GetInnerShell(i)));
    }

    return report;
}
}  // namespace BpxNsAlgorithms

