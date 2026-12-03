#ifndef BPX_ALGORITHMS_REVOLUTIONALGO_H_INCLUDED
#define BPX_ALGORITHMS_REVOLUTIONALGO_H_INCLUDED

#include "BpxPoint3d.h"
#include "BpxShape.h"
#include "BpxVector3d.h"
#include "BpxNs.h"

namespace BpxNsAlgorithms
{

/**
 * @brief 旋转（回转）建模算法（类名 = 文件名）
 * @details
 *   把平面轮廓绕固定轴旋转 `angle` 弧度，生成旋转体：
 *   - **整周（angle = 2π）**：没有端盖，侧面首尾用同一条接缝边正反各一次，
 *     轮廓端点落在轴上时自动退化成极点（球、锥、纺锤体都靠这条规则）；
 *   - **部分角（0 < angle < 2π）**：两侧各加一张平面端盖，端盖是轮廓（含内环）
 *     在起始/终止角上的副本。
 *
 *   侧面用 `BpxRevolutionSurface`：u 是轮廓曲线参数、v 是旋转角（弧度），
 *   与 `BpxMakeRevolution` 的公开语义一致。
 *
 * @par 轮廓约束
 *   - Wire / Face，且必须共面（沿用 `BpxProfilePlaneAlgo`）；
 *   - 闭合轮廓可带内环（孔）；整周时轮廓不得与轴相交（端点可以落在轴上）；
 *   - 开口链（不闭合）只允许整周，且两个端点都必须落在轴上（球的经线就是这个形状）。
 */
class BpxRevolutionAlgo final
{
public:
    /**
     * @brief 执行旋转建模
     * @param profile 闭合线框/面，或两端落在轴上的开口链（整周）
     * @param axisOrigin 轴上一点
     * @param axisDirection 轴方向（内部单位化）
     * @param angleRadians 旋转角（弧度），(0, 2π]，接近 2π 视为整周
     * @return 结果图里的 BpxSolid
     * @throw std::invalid_argument 轮廓非法、轴非法、角非法、或结果不是闭合流形
     */
    static BpxHandle<BpxShape> Profile(
        const BpxShape& profile,
        const BpxPoint3d& axisOrigin,
        const BpxVector3d& axisDirection,
        double angleRadians);

    /// 角度是否视为整周（2π 容差 1e-9）
    static bool IsFullTurn(double angleRadians) noexcept;
};

}  // namespace BpxNsAlgorithms
#endif  // BPX_ALGORITHMS_REVOLUTIONALGO_H_INCLUDED
