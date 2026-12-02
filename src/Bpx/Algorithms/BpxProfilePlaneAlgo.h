#ifndef BPX_ALGORITHMS_PROFILEPLANE_H_INCLUDED
#define BPX_ALGORITHMS_PROFILEPLANE_H_INCLUDED

#include "BpxPoint3d.h"
#include "BpxShape.h"
#include "BpxVector3d.h"

#include <vector>
#include "BpxNs.h"

namespace BpxNsTopology { class BpxTpWire; }
namespace BpxNsAlgorithms
{

/**
 * @brief 拉伸轮廓的环列表
 * @ingroup Algorithms
 */
struct BpxProfileLoops
{
    const BpxTpWire* Outer = nullptr;
    std::vector<const BpxTpWire*> Inner;
};

/**
 * @brief 平面轮廓坐标系
 * @ingroup Algorithms
 */
struct BpxProfilePlane
{
    BpxPoint3d Origin;
    BpxVector3d Normal;
    BpxVector3d UDirection;
    BpxVector3d VDirection;
    double MaxDeviation = 0.0;
};

/**
 * @brief 平面轮廓分析算法（类名 = 文件名）
 * @details 两个入口；数据载体是文件内的 `BpxProfileLoops` / `BpxProfilePlane`。
 */
class BpxProfilePlaneAlgo final
{
public:
    /**
     * @brief 从线框/面提取闭合环
     * @param profile 必须是 Wire 或 Face；Face 返回外环与全部内环
     * @param tolerance 闭合与平面性容差（mm）
     * @throw std::invalid_argument 类型不符、环为空或未闭合
     * @note 返回的是只读指针，生命周期由 profile 的 BpxShape 保证。
     */
    static BpxProfileLoops ExtractLoops(
        const BpxShape& profile,
        double tolerance = 1e-7);

    /**
     * @brief 拟合平面轮廓坐标系并校验共面性
     * @details 对每条边的曲线均匀采样，以第一个采样点为原点、最大跨度方向为 U，
     *          由叉积确定法向；若任一采样点偏离平面超过 tolerance 则拒绝。
     * @param profile 必须是闭合 Wire 或 Face
     * @param tolerance 共面容差（mm）
     * @throw std::invalid_argument 轮廓退化、非平面或无法确定坐标系
     */
    static BpxProfilePlane AnalyzePlanar(
        const BpxShape& profile,
        double tolerance = 1e-7);
};

}  // namespace BpxNsAlgorithms
#endif // BPX_ALGORITHMS_PROFILEPLANE_H_INCLUDED
