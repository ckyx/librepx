
#include "BpxTpIndex.h"
#include "BpxNs.h"

namespace BpxNsShape
{

// 根据 Shell 重建索引
void BpxTpIndex::Rebuild(const BpxTpShell& shell)
{
    m_EdgeCoEdges.clear();
    m_CoEdgeFaces.clear();

    for (std::size_t i = 0; i < shell.FaceCount(); ++i)
    {
        const BpxTpFace& face = shell.GetFace(i);

        auto indexWire = [&](const BpxTpWire& wire)
        {
            for (std::size_t j = 0; j < wire.CoEdgeCount(); ++j)
            {
                const BpxTpCoEdge& coEdge = wire.GetCoEdge(j);

                const BpxTpEdge& edge = coEdge.GetEdge();

                m_EdgeCoEdges[&edge].push_back(&coEdge);

                m_CoEdgeFaces[&coEdge] = &face;
            }
        };

        // 外环与全部内环都要登记，否则带孔面的内环边只会被一个 CoEdge 引用
        indexWire(face.OuterWire());

        for (std::size_t k = 0; k < face.InnerWireCount(); ++k)
        {
            indexWire(face.GetInnerWire(k));
        }
    }

    m_IndexedShell = &shell;
}

// 查询一条 Edge 被哪些 CoEdge 使用
std::vector<const BpxTpCoEdge*> BpxTpIndex::FindCoEdges(
    const BpxTpEdge& edge
) const
{
    auto it = m_EdgeCoEdges.find(&edge);

    if (it == m_EdgeCoEdges.end())
    {
        return {};
    }

    return it->second;
}

// 查询一条 Edge 邻接的 Face
std::vector<const BpxTpFace*> BpxTpIndex::FindAdjacentFaces(
    const BpxTpEdge& edge
) const
{
    std::vector<const BpxTpFace*> result;

    auto it = m_EdgeCoEdges.find(&edge);

    if (it == m_EdgeCoEdges.end())
    {
        return result;
    }

    std::unordered_set<const BpxTpFace*> uniqueFaces;

    for (const BpxTpCoEdge* coEdge : it->second)
    {
        auto faceIt = m_CoEdgeFaces.find(coEdge);

        if (faceIt == m_CoEdgeFaces.end())
        {
            continue;
        }

        const BpxTpFace* face = faceIt->second;

        if (uniqueFaces.insert(face).second)
        {
            result.push_back(face);
        }
    }

    return result;
}

bool BpxTpIndex::IsClosedManifoldShell(const BpxTpShell& shell) const
{
    if (m_IndexedShell != &shell)
    {
        return false;
    }

    if (shell.IsEmpty())
    {
        return false;
    }

    if (m_EdgeCoEdges.empty())
    {
        return false;
    }

    for (const auto& entry : m_EdgeCoEdges)
    {
        const auto& coEdges = entry.second;

        if (coEdges.size() != 2)
        {
            return false;
        }

        // 并且必须来自两个不同的 Face；唯一例外是**周期面接缝**：闭合轮廓
        // 拉伸出的圆柱/圆环侧面，同一条竖边被同一张面正反向各用一次。
        const auto adjacentFaces =
            FindAdjacentFaces(*entry.first);

        if (adjacentFaces.size() != 2)
        {
            bool seamOfSingleFace = false;
            if (adjacentFaces.size() == 1 && coEdges.size() == 2)
            {
                const auto& first = coEdges[0];
                const auto& second = coEdges[1];
                seamOfSingleFace =
                    first != nullptr && second != nullptr &&
                    first->Orientation() != second->Orientation();
            }
            if (!seamOfSingleFace)
                return false;
        }
    }

    return true;
}

void BpxTpIndex::Clear() noexcept
{
    m_EdgeCoEdges.clear();
    m_CoEdgeFaces.clear();
    m_IndexedShell = nullptr;
}
}  // namespace BpxNsShape

