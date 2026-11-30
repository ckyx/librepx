#ifndef BPX_MODELING_SHELLMAKER_H_INCLUDED
#define BPX_MODELING_SHELLMAKER_H_INCLUDED

#include "BpxMaker.h"
#include "BpxPoint3d.h"
#include "BpxTypedShape.h"

#include <vector>

/// 壳建模器：一组面形状 → 壳，或一组面环点列 → 壳
class BpxShellMaker final : public BpxMaker
{
public:
    /// 一组面环点列 → 壳
    explicit BpxShellMaker(
        const std::vector<std::vector<BpxPoint3d>>& faces);

    /**
     * @brief 一组面形状 → 壳
     * @param faces  面形状列表（壳持有拥有句柄）
     * @param closed 为真时要求这些面组成闭合流形，否则抛 std::invalid_argument
     * @throw std::invalid_argument 含非 Face 形状，或要求闭合但不构成闭合流形
     */
    explicit BpxShellMaker(
        std::vector<BpxShape> faces,
        bool closed = false);

    /// 类型化结果：失败时为 EmptyShape / InvalidTopology
    BpxResult<BpxShell> Make() const noexcept
    {
        return this->MakeAs<BpxShell>();
    }
};

#endif  // BPX_MODELING_SHELLMAKER_H_INCLUDED
