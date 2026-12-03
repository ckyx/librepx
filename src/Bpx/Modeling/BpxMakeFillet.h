#ifndef BPX_MODELING_MAKEFILLET_H_INCLUDED
#define BPX_MODELING_MAKEFILLET_H_INCLUDED

#include "BpxMakeShape.h"
#include "BpxTypedShape.h"
#include "BpxNs.h"

namespace BpxNsModeling
{

/**
 * @brief 圆角建模器：形状中一条直棱 → 等半径圆柱过渡面
 * @ingroup Modeling
 *
 * @details
 *   由「形状 + 棱」定位圆角位置：形状里引用这条棱的面必须恰好两张（面、壳、体、
 *   复合都可作为形状输入，递归找面），据此确定两侧平面，在棱上生成等半径圆角。
 *
 *   - 结果是一张自包含的 `BpxTpGraph`，`Compound` 内含三张面：
 *     第一张面裁后片、第二张面裁后片、圆柱过渡面（顺序按形状遍历顺序）；
 *   - 过渡面是精确 `BpxCylinderSurface`，切口是 `BpxLine3d`，两端圆弧是
 *     `BpxCircle3d`，不做任何离散近似；
 *   - 三张面共用切线与顶点，输入形状可在构造后销毁。
 *
 *   本类只做类型校验、找面与转发，几何实现在
 *   `src/Bpx/Algorithms/BpxFilletAlgo.h`（由 `Bpx.Algorithms` 提供）。
 *
 *   **限制**：只支持凸棱；棱线两端没有相邻面收口，结果是开壳。
 */
class BpxMakeFillet final : public BpxMakeShape
{
public:
    /**
     * @brief 在形状中一条共享直棱上做等半径圆角
     * @param shape           包含这条棱的形状（面/壳/体/复合均可）
     * @param edge            圆角所依据的棱（必须是直线边）
     * @param radius          圆角半径（> 0，mm）
     * @param linearTolerance 容差（<= 0 时取 1e-9）
     * @throw std::invalid_argument 形状为空、棱类型不符、形状中引用该棱的面不是恰好
     *        两张、半径为非正，或几何上不支持（非平面面 / 非直棱 / 凹棱 / 半径过大）
     */
    BpxMakeFillet(
        const BpxShape& shape,
        const BpxShape& edge,
        double radius,
        double linearTolerance = 0.0);

    /// 类型化结果：三张面的 Compound（裁后片 ×2 + 圆柱过渡面）
    BpxResult<BpxCompound> Make() const noexcept
    {
        return this->MakeAs<BpxCompound>();
    }
};

}  // namespace BpxNsModeling
#endif  // BPX_MODELING_MAKEFILLET_H_INCLUDED
