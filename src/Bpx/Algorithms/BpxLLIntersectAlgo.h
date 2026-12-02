/**
 * @file    BpxLLIntersectAlgo.h
 * @brief   直线 × 直线求交（最近点、参数、平行/重合分类）
 * @ingroup Algorithms
 *
 * @details
 *   两条无限直线
 *   @f$ L_1(t_1) = O_1 + t_1 D_1 @f$、@f$ L_2(t_2) = O_2 + t_2 D_2 @f$，
 *   求使 @f$ |L_1(t_1) - L_2(t_2)| @f$ 最小的参数对，再按距离分类：
 *
 *   - 距离 ≤ 线性容差 且方向不平行 → `Ok`，`Point` 取两点中点；
 *   - 方向平行（|D1×D2| 小），且直线间距离 ≤ 线性容差 → `Coincident`；
 *   - 方向平行但错开 → `Parallel`，不报点；
 *   - 非平行但距离 > 线性容差 → `NoIntersection`（异面直线），仍报最近点，
 *     便于调用方量距离或做「容差放宽后是否可接受」的二次判断。
 *
 *   方向向量不要求单位化：内部按 Gram 矩阵求解，长度差异不影响参数定义
 *   （`t` 始终相对传入的 `D`）。退化输入（零方向、非有限分量）报 `Degenerate`。
 */
#ifndef BPX_LL_INTERSECT_ALGO_H_INCLUDED
#define BPX_LL_INTERSECT_ALGO_H_INCLUDED

#include "BpxIntersectSupportAlgo.h"
#include "BpxLine3d.h"
#include "BpxPoint3d.h"
#include "BpxTolerance.h"
#include "BpxNs.h"

namespace BpxNsAlgorithms
{

/**
 * @brief 两直线求交结果
 *
 * @details
 *   `Point1`/`Point2` 是各自直线上的最近点，`Point` 是二者中点（只在 `Ok`
 *   时有明确「交点」含义）。`Distance` 是最近点距离，`Gap` 是否落在容差内
 *   由 `Status` 表达，调用方不需要自己再比一遍。
 */
struct BpxLLIntersectResult
{
    BpxIntersectStatus Status = BpxIntersectStatus::NoIntersection;
    BpxPoint3d Point = BpxPoint3d(0.0, 0.0, 0.0);   ///< 交点（Ok 时为中点）
    BpxPoint3d Point1 = BpxPoint3d(0.0, 0.0, 0.0);  ///< 直线 1 上的最近点
    BpxPoint3d Point2 = BpxPoint3d(0.0, 0.0, 0.0);  ///< 直线 2 上的最近点
    double Parameter1 = 0.0;                   ///< 直线 1 的最近点参数
    double Parameter2 = 0.0;                   ///< 直线 2 的最近点参数
    double Distance = 0.0;                     ///< 最近点距离（mm）
};

/**
 * @brief 直线 × 直线求交算法
 *
 * @details
 *   类本身无状态、无可变成员，只提供静态入口，便于在算法链里直接调用
 *   而不必构造对象。参数域（线段区间）的判断由调用方在拿到 `t` 后自行做，
 *   本算法只用无限直线语义——这与 `BpxLine3d` 的定义一致。
 */
class BpxLLIntersectAlgo final
{
public:
    BpxLLIntersectAlgo() = delete;

    /**
     * @brief 求两条无限直线的最近点对并分类
     * @param first  直线 1
     * @param second 直线 2
     * @param tolerance 容差（线性判距离、角度判平行）
     * @return 结果；退化输入返回 `Degenerate`
     */
    static BpxLLIntersectResult Intersect(
        const BpxLine3d& first,
        const BpxLine3d& second,
        const BpxTolerance& tolerance = BpxDefaultTolerance());
};

}  // namespace BpxNsAlgorithms
#endif  // BPX_LL_INTERSECT_ALGO_H_INCLUDED
