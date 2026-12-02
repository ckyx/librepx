#ifndef BPX_TOPOLOGY_WIRE_H_INCLUDED
#define BPX_TOPOLOGY_WIRE_H_INCLUDED

#include "BpxHandle.h"
#include "BpxTpCoEdge.h"
#include "BpxTpShape.h"

#include <cstddef>
#include <stdexcept>
#include <vector>
#include "BpxNs.h"

namespace BpxNsTopology
{

/** @brief 线框的拓扑标识类型（BpxId 的别名，保留旧名以兼容既有调用） */
using WireId = BpxId;

/**
 * @note 线框是 BpxTpShape 的派生实体（BpxShapeType::Wire）。它按顺序以句柄引用 CoEdge：
 *       由上层拓扑存储建立的关系持有拥有句柄，借用句柄只登记引用、不参与计数。
 *       Reverse() 不是简单地翻标记——它同时倒序 CoEdge 序列并翻转每个 CoEdge 的方向，
 *       使整条路径真正反向。
 */
class BpxTpWire final : public BpxTpShape
{
public:
    explicit BpxTpWire(BpxId id, BpxGraphToken graphToken = 0);

    BpxTpWire(const BpxTpWire&) = delete;
    BpxTpWire& operator=(const BpxTpWire&) = delete;
    BpxTpWire(BpxTpWire&&) = delete;
    BpxTpWire& operator=(BpxTpWire&&) = delete;
    ~BpxTpWire() = default;

    BpxId Id() const noexcept;

    /**
     * @brief 追加一条共边（持有句柄）
     * @param coEdge 共边句柄（拥有引用，线框存活期间保活该共边；借用句柄只登记引用）
     * @throw std::invalid_argument 句柄为空
     * @note  同一 CoEdge 重复追加仅会重复引用。
     */
    void AddCoEdge(BpxHandle<BpxTpCoEdge> coEdge);

    /**
     * @brief 追加一条共边（借用）
     * @param coEdge 共边（非拥有引用，须在本线框存活期间有效）
     * @note  只登记借用关系，不增加引用计数；同一 CoEdge 重复追加仅会重复引用。
     */
    void AddCoEdge(const BpxTpCoEdge& coEdge);

    std::size_t CoEdgeCount() const noexcept;
    const BpxTpCoEdge& GetCoEdge(std::size_t index) const;
    bool IsConnected() const noexcept;
    bool IsClosed() const noexcept;

    /**
     * @brief 整条线框反向
     * @details 倒序 CoEdge 序列，逐条翻转其方向，再翻转自身方向标记；连通性与闭合性不变。
     */
    void Reverse() override;

private:

    // 关系句柄：存储建立的关系持拥有句柄；借用句柄不参与计数。
    // 用非 const 句柄是为了 Reverse() 能真正翻转每一段的方向；对外仍只暴露常量引用。
    std::vector<BpxHandle<BpxTpCoEdge>> m_CoEdges;
};

}  // namespace BpxNsTopology
#endif // BPX_TOPOLOGY_WIRE_H_INCLUDED
