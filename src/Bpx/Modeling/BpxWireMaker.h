#ifndef BPX_MODELING_WIREMAKER_H_INCLUDED
#define BPX_MODELING_WIREMAKER_H_INCLUDED

#include "BpxMaker.h"
#include "BpxPoint3d.h"
#include "BpxTypedShape.h"

#include <vector>

/// 线框建模器：点列 → 折线，或已有边序列 → 有序的 CoEdge 链
class BpxWireMaker final : public BpxMaker
{
public:
    /// 点列 → 折线线框
    explicit BpxWireMaker(
        const std::vector<BpxPoint3d>& points,
        bool closed = false);

    /**
     * @brief 有序边序列 → 线框
     * @param edges  边形状（必须按首尾相接的顺序给出，方向可正可反，自动推断）
     * @param closed 为真时要求整条线框闭合，否则抛 std::invalid_argument
     * @throw std::invalid_argument 列表为空、含非 Edge 形状、边不首尾相接
     */
    explicit BpxWireMaker(
        std::vector<BpxShape> edges,
        bool closed = false);

    /// 类型化结果：失败时为 EmptyShape / InvalidTopology
    BpxResult<BpxWire> Make() const noexcept
    {
        return this->MakeAs<BpxWire>();
    }
};

#endif  // BPX_MODELING_WIREMAKER_H_INCLUDED
