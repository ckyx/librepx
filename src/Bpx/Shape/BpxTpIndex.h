
#ifndef __BpxTopoIndex_H__
#define __BpxTopoIndex_H__

#include "BpxTpShell.h"
#include "BpxTpFace.h"
#include "BpxTpEdge.h"

#include <unordered_map>
#include <unordered_set>
#include <vector>
#include "BpxNs.h"

namespace BpxNsShape
{

class BpxTpIndex final
{
public:

    BpxTpIndex() = default;

    BpxTpIndex(const BpxTpIndex&) = delete;
    BpxTpIndex& operator=(const BpxTpIndex&) = delete;

    BpxTpIndex(BpxTpIndex&&) = delete;
    BpxTpIndex& operator=(BpxTpIndex&&) = delete;

    ~BpxTpIndex() = default;

    // 根据 Shell 重建索引
    void Rebuild(const BpxTpShell& shell);
    // 查询一条 Edge 被哪些 CoEdge 使用
    std::vector<const BpxTpCoEdge*> FindCoEdges(const BpxTpEdge& edge) const;
    // 查询一条 Edge 邻接的 Face
    std::vector<const BpxTpFace*> FindAdjacentFaces(const BpxTpEdge& edge) const;
    bool IsClosedManifoldShell(const BpxTpShell& shell) const;
    void Clear() noexcept;

private: 
    const BpxTpShell* m_IndexedShell {nullptr};
    // Edge - 使用它的 CoEdge 集合
    std::unordered_map<
        const BpxTpEdge*,
        std::vector<const BpxTpCoEdge*>
    > m_EdgeCoEdges; 
    // CoEdge - 所属 Face
    std::unordered_map<
        const BpxTpCoEdge*,
        const BpxTpFace*
    > m_CoEdgeFaces;
};

}  // namespace BpxNsShape
#endif // __BpxTopoIndex_H__
