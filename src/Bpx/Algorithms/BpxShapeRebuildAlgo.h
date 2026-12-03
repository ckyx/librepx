/**
 * @file    BpxShapeRebuildAlgo.h
 * @brief   形状重建：把一个形状的拓扑整体重建进指定仓储（跨图装配用）
 * @ingroup Algorithms
 *
 * @details
 *   布尔流水线里每个算法都各自建图（面裁剪、印线各自一个 `BpxTpGraph`），要把
 *   多张子面装进同一个复合体，必须先把它们重建到同一张图里，否则子形状的图会
 *   在函数返回时销毁，留下悬空引用。
 *
 *   重建是**几何保真**的：曲线、曲面、pcurve 全部 `Clone()`，顶点按容差池化，
 *   边按「几何 + 参数区间」去重，因此同一条交线切出来的两片在缝上仍是同一条边。
 */
#ifndef BPX_ALGORITHMS_SHAPE_REBUILD_ALGO_H_INCLUDED
#define BPX_ALGORITHMS_SHAPE_REBUILD_ALGO_H_INCLUDED

#include "BpxResult.h"
#include "BpxShape.h"
#include "BpxTpShape.h"
#include "BpxTpStorage.h"
#include "BpxNs.h"

namespace BpxNsAlgorithms
{

class BpxShapeRebuildAlgo final
{
public:
    /**
     * @brief 把形状重建到新图，返回可直接装配的 `BpxShape`
     * @param source          待重建的形状（顶点/边/线框/面/壳/体/复合体）
     * @param linearTolerance 容差（<= 0 时取仓储默认容差）
     * @return 新图上的形状；`Null` / 不支持的类型返回 `Unsupported`
     */
    static BpxResult<BpxShape> Rebuild(
        const BpxTpShape& source,
        double linearTolerance = 0.0);

    /**
     * @brief 把形状重建进已有仓储（调用方负责仓储生命周期）
     * @param storage         目标仓储（可能已有其它形状，顶点/边会与既有几何池化去重）
     * @param source          待重建的形状
     * @param linearTolerance 容差（<= 0 时取仓储默认容差）
     * @return 目标仓储中的新形状
     * @throw std::invalid_argument 形状为空或类型不支持
     */
    static BpxTpShape& RebuildInto(
        BpxTpStorage& storage,
        const BpxTpShape& source,
        double linearTolerance = 0.0);
};

}  // namespace BpxNsAlgorithms
#endif  // BPX_ALGORITHMS_SHAPE_REBUILD_ALGO_H_INCLUDED
