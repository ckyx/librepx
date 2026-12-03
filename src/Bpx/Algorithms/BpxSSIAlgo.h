/**
 * @file    BpxSSIAlgo.h
 * @brief   曲面 × 曲面精确求交：只输出解析曲线（直线 / 圆 / 椭圆）
 * @ingroup Algorithms
 *
 * @details
 *   布尔需要"保留解析曲面"，因此交线也必须是解析的，不能是折线。本算法对
 *   能闭式表达的组合直接给解析曲线；没有解析表达的组合返回 `Unsupported`，
 *   绝不降级成采样折线。
 *
 * @par 支持组合
 *   | 组合 | 交线 |
 *   | --- | --- |
 *   | 平面 × 平面 | 直线（重合时 `Coincident`） |
 *   | 平面 × 圆柱（正交 / 斜交） | 圆 / 椭圆（半轴 `R/|cosθ|` 与 `R`） |
 *   | 平面 × 圆柱（轴线平行于平面） | 两条母线（相切时一条，距离大于半径时为空） |
 *   | 平面 × 球 | 圆（半径 `sqrt(R²-d²)`） |
 *   | 球 × 球 | 圆 |
 *   | 圆柱 × 圆柱（同轴 / 轴线共线） | 曲面重合，`Coincident` |
 *
 *   其余组合（圆锥、环面、NURBS、异轴圆柱等）返回 `Unsupported`。
 *
 * @par 精度
 *   交线参数不经采样：圆/椭圆的圆心、半径、半轴由曲面参数闭式给出；仅当
 *   轴线与平面几乎平行（`|cosθ|` 小于容差）时按两条母线处理，需由调用方
 *   用容差判断是否退化。
 */
#ifndef BPX_ALGORITHMS_SSI_ALGO_H_INCLUDED
#define BPX_ALGORITHMS_SSI_ALGO_H_INCLUDED

#include "BpxCurve3d.h"
#include "BpxHandle.h"
#include "BpxResult.h"
#include "BpxSurface3d.h"
#include "BpxNs.h"

#include <vector>

namespace BpxNsAlgorithms
{

/**
 * @brief 一条精确交线
 * @details `Curve` 是完整基曲线（`BpxLine3d` / `BpxCircle3d` / `BpxEllipse3d`），
 *          参数区间由面裁剪阶段按边界求出，这里不裁剪。
 */
struct BpxIntersectCurve
{
    BpxHandle<BpxCurve3d> Curve;
    /// 基曲线是否自身闭合（圆、椭圆为 true，直线为 false）
    bool Closed = false;
};

/**
 * @brief 求交结果
 * @details `Coincident` 为真表示两张曲面重合（交线不是曲线而是整张面），
 *          此时 `Curves` 为空。
 */
struct BpxSSIResult
{
    BpxStatus Status = BpxStatus::Ok;
    std::vector<BpxIntersectCurve> Curves;
    bool Coincident = false;
};

/**
 * @brief 曲面 × 曲面精确求交（类名 = 文件名）
 */
class BpxSSIAlgo final
{
public:
    /**
     * @brief 求两张曲面的交线
     * @param first           第一张曲面
     * @param second          第二张曲面
     * @param linearTolerance 退化判定容差（<= 0 时取 1e-9）
     * @return `Ok`（可能 `Curves` 为空，表示不相交）、`Unsupported`（无解析表达）
     */
    static BpxSSIResult Intersect(
        const BpxSurface3d& first,
        const BpxSurface3d& second,
        double linearTolerance = 0.0);
};

}  // namespace BpxNsAlgorithms
#endif  // BPX_ALGORITHMS_SSI_ALGO_H_INCLUDED
