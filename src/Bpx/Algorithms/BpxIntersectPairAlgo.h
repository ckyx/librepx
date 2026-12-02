/**
 * @file    BpxIntersectPairAlgo.h
 * @brief   面配对：按包围盒把「根本不可能相交」的面片对提前剔除（P5）
 * @ingroup Algorithms
 *
 * @details
 *   面面求交的代价几乎全在「本来就不相交」的那些对上：一张 38 个面的零件有
 *   703 对面，逐对跑种子扫描往往是几百次空跑。本算法把这一步换成扫掠配对
 *   （sweep and prune）：
 *
 *   1. 所有盒按 `Min.X` 排序；
 *   2. 沿 X 方向推进，当前盒只与「起点还没越过自己终点」的后续盒比较
 *      （`Min.X - margin <= Max.X + margin`）；
 *   3. 再在 Y/Z 两个方向做一次重叠判定，两个方向都真才算候选对。
 *
 *   得到的候选对交给 `BpxFFIntersectAlgo` 去算交线，没进候选对的面片对可以
 *   直接跳过——盒是保守的（按参数域采样并外扩），所以漏判只会发生在盒本身
 *   失真的场合（极端弯曲的 NURBS 补片），见下方注意。
 *
 * @par 为什么不是「真 BVH」
 *   典型零件层面数在几十到几千，扫掠配对在这个量级已经是内存友好、代码短、
 *   无分配热点（只排一次序）的最优解；层次包围盒的查询优势要到上万面片才
 *   显现，而那时瓶颈会先落在求交本身。接口留成「输入盒 → 输出索引对」，
 *   将来换 BVH 只换实现，调用方不动。
 *
 * @par 保守性
 *   盒由 `BpxSurfacePatchBoxAlgo` 按采样估算并沿对角线外扩 2%，`Margin`
 *   在此之上再外扩。若补片弯曲剧烈（单方向参数跨度内转过大角度），采样盒
 *   可能低估真实几何范围，此时应把 `Margin` 给到壁厚量级，或加大采样密度。
 */
#ifndef BPX_ALGORITHMS_INTERSECTPAIRALGO_H_INCLUDED
#define BPX_ALGORITHMS_INTERSECTPAIRALGO_H_INCLUDED

#include "BpxIntersectSupportAlgo.h"

#include <cstddef>
#include <vector>
#include "BpxNs.h"

namespace BpxNsAlgorithms
{

/**
 * @brief 一对候选面片（原始输入数组里的下标，恒满足 First < Second）
 */
struct BpxIntersectPair
{
    std::size_t First = 0;
    std::size_t Second = 0;
};

/**
 * @brief 面配对的可调参数
 */
struct BpxIntersectPairOptions
{
    /// 在盒外额外放宽的距离（mm）：薄壁、贴合面、容差内接触都要靠它兜住
    double Margin = 0.0;

    /// 候选对上限（0 表示不限）；给个上限可防病态模型一把召回上千对
    std::size_t MaxPairs = 0;

    /// 采样密度：把补片换算成盒时每方向的段数（下限 4）
    int SamplesPerDirection = 9;
};

/**
 * @brief 面配对结果
 *
 * @details
 *   `Pairs` 是候选对；`CandidateCount` 是扫掠初筛通过的对数（含后来被 Y/Z
 *   判据剔除的），`RejectedCount` 是被 Y/Z 判据剔除的对数，`InvalidCount`
 *   是输入里盒无效、直接跳过的面片数。三者加起来能解释「为什么只剩下这些
 *   对」，便于在诊断字段里回溯。
 */
struct BpxIntersectPairResult
{
    std::vector<BpxIntersectPair> Pairs;
    std::size_t BoxCount = 0;
    std::size_t CandidateCount = 0;
    std::size_t RejectedCount = 0;
    std::size_t InvalidCount = 0;
    /// 是否被 `MaxPairs` 截断
    bool Truncated = false;
};

/**
 * @brief 面配对算法（类名 = 文件名）
 * @details 唯一入口 `Compute`（盒重载 / 补片重载）；数据载体在文件内。
 */
class BpxIntersectPairAlgo final
{
public:
    /**
     * @brief 用包围盒做面配对
     * @param boxes   各面片的轴对齐盒（无效盒会被跳过并计入 `InvalidCount`）
     * @param options 外扩距离、候选对上限、采样密度（仅补片重载使用）
     * @return 候选对与统计；输入为空或全部无效时 `Pairs` 为空
     */
    static BpxIntersectPairResult Compute(
        const std::vector<BpxSurfacePatchBox>& boxes,
        const BpxIntersectPairOptions& options = BpxIntersectPairOptions());

    /**
     * @brief 直接用补片做面配对（内部按 `SamplesPerDirection` 折算成盒）
     * @param patches 各面片的显式参数域补片（`Valid() == false` 计入 `InvalidCount`）
     * @param options 同盒版本；`SamplesPerDirection` 在这里起作用
     */
    static BpxIntersectPairResult Compute(
        const std::vector<BpxSurfacePatch>& patches,
        const BpxIntersectPairOptions& options = BpxIntersectPairOptions());
};

}  // namespace BpxNsAlgorithms
#endif  // BPX_ALGORITHMS_INTERSECTPAIRALGO_H_INCLUDED
