/**
 * @file    BpxFilletAlgo.h
 * @brief   圆角：在两张平面面的公共棱边上生成等半径圆柱过渡面
 * @ingroup Algorithms
 *
 * @details
 *   只处理「两块**平面面**共一条**直线**棱、且该棱是凸棱」的基本情形：
 *
 *   - 过渡面是精确圆柱面（半径即圆角半径），轴线平行于原棱线，曲面类型仍是
 *     `BpxCylinderSurface`，不做任何离散近似；
 *   - 两张原面各自被一条与棱线平行、距离 `r / tan(θ/2)` 的直线切掉靠棱的一侧，
 *     切口用 `BpxFaceTrimAlgo::SplitBySegment`（直线仍是 `BpxLine3d`）；
 *   - 圆柱面片的外环 = 两条切线 + 两端圆弧，圆弧是精确 `BpxCircle3d`。
 *
 *   **限制**：只支持凸棱（凹棱要补料，需要另外的延伸路径）；棱线两端暂无相邻面
 *   收口，输出是开壳（后续接入整实体时再补端部）。
 */
#ifndef BPX_ALGORITHMS_FILLET_ALGO_H_INCLUDED
#define BPX_ALGORITHMS_FILLET_ALGO_H_INCLUDED

#include "BpxResult.h"
#include "BpxShape.h"
#include "BpxTpEdge.h"
#include "BpxTpFace.h"
#include "BpxNs.h"

namespace BpxNsAlgorithms
{

class BpxFilletAlgo final
{
public:
    /**
     * @brief 在两张平面面的公共直棱上做等半径圆角
     * @param first           第一张面（平面面）
     * @param second          第二张面（平面面）
     * @param edge            first 与 second 的公共棱（直线边）
     * @param radius          圆角半径（必须 > 0）
     * @param linearTolerance 容差（<= 0 时取 1e-9）
     * @return `Compound`（`0` 第一张面裁后片、`1` 第二张面裁后片、`2` 圆柱过渡面）；
     *         非平面面 / 非直棱 / 凹棱 / 半径非法 / 切线与面尺寸冲突 → `Unsupported`
     */
    static BpxResult<BpxShape> FilletEdge(
        const BpxTpFace& first,
        const BpxTpFace& second,
        const BpxTpEdge& edge,
        double radius,
        double linearTolerance = 0.0);
};

}  // namespace BpxNsAlgorithms
#endif  // BPX_ALGORITHMS_FILLET_ALGO_H_INCLUDED
