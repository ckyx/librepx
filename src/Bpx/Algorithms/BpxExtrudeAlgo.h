#ifndef BPX_ALGORITHMS_EXTRUDE_H_INCLUDED
#define BPX_ALGORITHMS_EXTRUDE_H_INCLUDED

#include "BpxHandle.h"
#include "BpxShape.h"
#include "BpxVector3d.h"
#include "BpxNs.h"

namespace BpxNsAlgorithms
{

/**
 * @brief 拉伸算法（类名 = 文件名）
 * @details 位移换算与轮廓拉伸两个入口，由 `BpxMakeExtrusion` 转发调用。
 */
class BpxExtrudeAlgo final
{
public:
    /**
     * @brief 把方向与高度换算为完整拉伸位移
     * @param direction 拉伸方向（不必单位化）
     * @param height    拉伸高度（> 0）
     * @return 方向单位化后乘以高度
     * @throw std::invalid_argument 方向为零/非有限，或高度非正
     */
    static BpxVector3d Displacement(
        const BpxVector3d& direction,
        double height);

    /**
     * @brief 平面闭合 Wire/Face 线性拉伸算法
     * @param profile      闭合 Wire 或 Face（必须是平面轮廓）
     * @param displacement 底边到顶边的完整位移（非零、有限）
     * @return 新建的自包含图及其 Solid 根
     * @throw std::invalid_argument 轮廓非法、位移与轮廓平面平行，或结果非闭合流形
     */
    static BpxHandle<BpxShape> Profile(
        const BpxShape& profile,
        const BpxVector3d& displacement);
};

}  // namespace BpxNsAlgorithms
#endif // BPX_ALGORITHMS_EXTRUDE_H_INCLUDED
