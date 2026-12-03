/**
 * @file    BpxChamferAlgo.h
 * @brief   倒角：在两张平面面的公共棱边上生成等距斜面
 * @ingroup Algorithms
 *
 * @details
 *   只处理「两块**平面面**共一条**直线**棱、且该棱是凸棱」的基本情形：
 *
 *   - 两张面各沿自身面内方向从棱线退开 `distance`，得到两条平行于棱线的切线；
 *   - 过渡面是过这两条切线的精确平面（`BpxPlaneSurface`），不做任何离散近似；
 *   - 两张原面各自用切线切掉靠棱的一侧（`BpxFaceTrimAlgo::SplitBySegment`）。
 *
 *   **限制**：只支持凸棱；棱线两端没有相邻面收口，输出是开壳。
 */
#ifndef BPX_ALGORITHMS_CHAMFER_ALGO_H_INCLUDED
#define BPX_ALGORITHMS_CHAMFER_ALGO_H_INCLUDED

#include "BpxResult.h"
#include "BpxShape.h"
#include "BpxTpEdge.h"
#include "BpxTpFace.h"
#include "BpxNs.h"

namespace BpxNsAlgorithms
{

class BpxChamferAlgo final
{
public:
    /**
     * @brief 在两张平面面的公共直棱上做等距倒角
     * @param first           第一张面（平面面）
     * @param second          第二张面（平面面）
     * @param edge            first 与 second 的公共棱（直线边）
     * @param distance        两张面各自从棱线退开的距离（必须 > 0）
     * @param linearTolerance 容差（<= 0 时取 1e-9）
     * @return `Compound`（`0` 第一张面裁后片、`1` 第二张面裁后片、`2` 平面过渡面）；
     *         非平面面 / 非直棱 / 凹棱 / 距离非法 / 切线与面尺寸冲突 → `Unsupported`
     */
    static BpxResult<BpxShape> ChamferEdge(
        const BpxTpFace& first,
        const BpxTpFace& second,
        const BpxTpEdge& edge,
        double distance,
        double linearTolerance = 0.0);
};

}  // namespace BpxNsAlgorithms
#endif  // BPX_ALGORITHMS_CHAMFER_ALGO_H_INCLUDED
