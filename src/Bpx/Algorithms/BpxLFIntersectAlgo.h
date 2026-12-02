/**
 * @file    BpxLFIntersectAlgo.h
 * @brief   直线 × 曲面求交（解析分支 + 通用数值分支）
 * @ingroup Algorithms
 *
 * @details
 *   输入一条无限直线 @f$ L(t) = O + t D @f$ 与一张曲面，输出落在曲面上的
 *   离散交点（含直线参数与曲面参数）。
 *
 *   **解析分支**（精确、闭式，不迭代）：
 *   - `BpxPlaneSurface`：直线与平面交于一点；直线平行于平面时区分
 *     「线在面内」（`Coincident`）与「无交点」（`Parallel`）；
 *   - `BpxCylinderSurface`：化为关于 t 的二次方程，0/1/2 个解；直线贴在
 *     柱面上时报 `Coincident`；
 *   - `BpxSphereSurface`：二次方程，判别式为零即相切（1 个解）。
 *
 *   **数值分支**（其余曲面：NURBS / Bézier / 旋转 / 扫掠 / 圆环）：
 *   先用名义参数域包围盒把直线截成有限区间，再在区间上加密采样，用
 *   「沿法向的有符号偏差」找变号区间并在其中二分求根，最后用点-曲面垂距
 *   校验。只有垂距落在线性容差内才认作交点。
 *
 * @note 数值分支只在**名义参数域包围盒内**搜索（圆柱 v 那种无界延拓不参与），
 *       这是刻意的保守策略：宁可报 `NoIntersection`，也不返回域外的不确定解。
 *       相切（重根）在解析分支可靠，在数值分支只在采样命中时给出。
 */
#ifndef BPX_LF_INTERSECT_ALGO_H_INCLUDED
#define BPX_LF_INTERSECT_ALGO_H_INCLUDED

#include "BpxIntersectSupportAlgo.h"
#include "BpxLine3d.h"
#include "BpxPoint3d.h"
#include "BpxSurface3d.h"
#include "BpxTolerance.h"

#include <cstddef>
#include <vector>
#include "BpxNs.h"

namespace BpxNsAlgorithms
{

/**
 * @brief 单条线-面交点
 *
 * @details
 *   `Point` 是交点，`LineParameter` 是 `BpxLine3d` 的参数 t（与传入方向
 *   定义一致），`U`/`V` 是曲面参数，便于调用方直接构造参数域线段或 pcurve。
 */
struct BpxLFIntersectHit
{
    BpxPoint3d Point = BpxPoint3d(0.0, 0.0, 0.0);
    double LineParameter = 0.0;
    double U = 0.0;
    double V = 0.0;
};

/**
 * @brief 直线 × 曲面求交结果
 *
 * @details
 *   `Status == Ok` 时 `Hits` 至少一个；`Coincident` 表示直线整条落在曲面上
 *   （此时 `Hits` 只给一个代表点，`LineOnSurface = true`）；`Parallel` / `NoIntersection`
 *   时 `Hits` 为空。`Status == NotConverged` 表示数值分支找到了候选但没通过
 *   垂距校验，`Hits` 里保留候选点供诊断，调用方不应把它当成真实交点。
 */
struct BpxLFIntersectResult
{
    BpxIntersectStatus Status = BpxIntersectStatus::NoIntersection;
    std::vector<BpxLFIntersectHit> Hits;
    bool LineOnSurface = false;  ///< 直线是否整条落在曲面上（Coincident）
};

/**
 * @brief 直线 × 曲面求交算法
 *
 * @details
 *   无状态类，只提供静态入口。解析分支按曲面具体类型分派（`dynamic_cast`），
 *   未识别类型走数值分支。
 */
class BpxLFIntersectAlgo final
{
public:
    BpxLFIntersectAlgo() = delete;

    /**
     * @brief 求直线与曲面的交点
     * @param line    无限直线
     * @param surface 目标曲面
     * @param tolerance 容差：线性判重合/距离，角度判平行与切向
     * @param maxHits  数值分支最多返回的交点数（解析分支最多 2 个）
     * @return 交点列表与状态
     */
    static BpxLFIntersectResult Intersect(
        const BpxLine3d& line,
        const BpxSurface3d& surface,
        const BpxTolerance& tolerance = BpxDefaultTolerance(),
        std::size_t maxHits = 32);

    /**
     * @brief 求直线与**有界补片**的交点（P3 显式域 API）
     *
     * @details
     *   与曲面版本的区别只有一处，但很关键：搜索区间来自补片的显式参数窗口，
     *   而不是名义域。圆柱 v 名义域是占位的 [0,1]，直线上真实交点常在 v = 50 mm
     *   之外——曲面版本根本搜不到，补片版本能。
     *
     *   解析曲面（平面/圆柱/球面）先按闭式算全解，再按窗口过滤 `U/V`；
     *   其余曲面走数值分支，包围盒由补片采样得到。
     *
     * @return 窗口内的交点；全部被滤掉时 `Status == NoIntersection`
     */
    static BpxLFIntersectResult Intersect(
        const BpxLine3d& line,
        const BpxSurfacePatch& patch,
        const BpxTolerance& tolerance = BpxDefaultTolerance(),
        std::size_t maxHits = 32);
};

}  // namespace BpxNsAlgorithms
#endif  // BPX_LF_INTERSECT_ALGO_H_INCLUDED
