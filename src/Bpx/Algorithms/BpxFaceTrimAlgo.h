/**
 * @file    BpxFaceTrimAlgo.h
 * @brief   面裁剪：用解析交线把一张面切成若干子面（保留原解析曲面）
 * @ingroup Algorithms
 *
 * @details
 *   布尔保留解析曲面的关键一步：面被切开后，子面仍然引用**同一张曲面**
 *   （`BpxCylinderSurface` 切完还是 `BpxCylinderSurface`），只是边界换成
 *   "交线段 + 原边界段"。本类当前实现第一条完整路径：
 *
 *   - **平面面 + 完全落在面内的闭合交线**（圆 / 椭圆）→ 切成两片：
 *     内部片（外环就是该交线）与外部片（原边界 + 该交线作为内环）。
 *
 *   交线必须在面的参数域内闭合且不与边界相交；跨越边界的拆环要等二维
 *   arrangement（下一步）接入，此时返回 `Unsupported`。
 *
 * @par 参数化
 *   平面面用 `(U, V)` 正交基把三维点投到 uv；交线必须是平面内的圆或椭圆
 *   （法向与面法向平行），且椭圆长轴与 uv 基对齐，才能给出解析 `BpxCircle2d` /
 *   `BpxEllipse2d` 作为 pcurve。其它情况返回 `Unsupported`。
 */
#ifndef BPX_ALGORITHMS_FACE_TRIM_ALGO_H_INCLUDED
#define BPX_ALGORITHMS_FACE_TRIM_ALGO_H_INCLUDED

#include "BpxCurve3d.h"
#include "BpxResult.h"
#include "BpxShape.h"
#include "BpxTpFace.h"
#include "BpxNs.h"

#include <vector>

namespace BpxNsAlgorithms
{

class BpxFaceTrimAlgo final
{
public:
    /**
     * @brief 用一条闭合交线把平面面切成内部片与外部片
     * @param face            待切的面（要求平面面）
     * @param curve           闭合交线（`BpxCircle3d` / `BpxEllipse3d`，位于面平面内）
     * @param linearTolerance 容差（<= 0 时取 1e-9）
     * @return `Compound`（两个 `Face`：内部片、外部片）；`Unsupported` 表示
     *         该组合尚未接入（非平面面、曲线上跨边界、交线不可参数化）
     */
    static BpxResult<BpxShape> SplitByClosedCurve(
        const BpxTpFace& face,
        const BpxCurve3d& curve,
        double linearTolerance = 0.0);

    /**
     * @brief 用一条面内直线段把平面面切成两片
     * @details
     *   线段两端必须落在面的外环边界上（容差内），中段整体在面内；两片都沿用
     *   原解析平面，公共边是同一条 `BpxLine3d`、两种朝向各用一次。这是平面
     *   实体求交（面 × 面交线是直线）之后印线的最小单元。
     * @param face            待切的面（要求平面面、单位正交 uv 基）
     * @param start           线段起点（在外环边界上）
     * @param end             线段终点（在外环边界上）
     * @param linearTolerance 容差（<= 0 时取 1e-9）
     * @return `Compound`（两个 `Face`）；`Unsupported` 表示非平面面、端点不在
     *         边界上、端点落在多处、线段跑到面外
     */
    static BpxResult<BpxShape> SplitBySegment(
        const BpxTpFace& face,
        const BpxPoint3d& start,
        const BpxPoint3d& end,
        double linearTolerance = 0.0);

    /**
     * @brief 用若干条 u = const 的母线把圆柱面片切成竖向条带
     * @details
     *   面必须是圆柱面，且外环恰好是「两条母线 + 两条圆弧」（圆周方向的一段，
     *   例如方块切圆柱后剩下的四分之一侧面）。每条刀线是一根母线（沿轴向的直线），
     *   位置由角度 `u` 给出；结果每片都是同一张 `BpxCylinderSurface` 上的子面片，
     *   边界 = 上下圆弧段 + 左右母线。
     * @param face            待切的圆柱面片
     * @param angles          刀线所在的 u 参数（弧度，必须严格落在两条母线的角度之间）
     * @param linearTolerance 容差（<= 0 时取 1e-9）
     * @return `Compound`（N+1 个 `Face`）；`Unsupported` 表示外环不是矩形参数块、
     *         曲面不是圆柱、刀线角度越界或重复
     */
    static BpxResult<BpxShape> SplitCylinderByGeneratrices(
        const BpxTpFace& face,
        const std::vector<double>& angles,
        double linearTolerance = 0.0);
};

}  // namespace BpxNsAlgorithms
#endif  // BPX_ALGORITHMS_FACE_TRIM_ALGO_H_INCLUDED
