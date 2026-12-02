/**
 * @file    BpxLLIntersect2dAlgo.h
 * @brief   参数平面（UV）里的线段 × 线段求交
 * @ingroup Algorithms
 *
 * @details
 *   裁剪与求交在 UV 域里都要解同一个方程：两条线段的交点落在各自参数区间的
 *   哪个位置。这里给出唯一一份实现，供后续 pcurve 与求交逻辑共用。
 *
 *   参数定义：`A(s) = a0 + s*(a1-a0)`、`B(t) = b0 + t*(b1-b0)`，
 *   结果为 `Point = A(Parameter1) = B(Parameter2)`。平行/共线不当作命中，
 *   由 `Collinear` 标记单独报出——裁剪遇到共线时要按重叠区间处理，不能当点。
 */
#ifndef BPX_ALGORITHMS_LLINTERSECT2DALGO_H_INCLUDED
#define BPX_ALGORITHMS_LLINTERSECT2DALGO_H_INCLUDED

#include "BpxPoint2d.h"
#include "BpxTolerance.h"
#include "BpxNs.h"

namespace BpxNsAlgorithms
{

/**
 * @brief 二维线段求交结果
 *
 * @details
 *   `Hit` 为真时 `Point` 有效且两个参数都在 [0,1]（按线段求交时）；
 *   `Collinear` 单独标记两段共线（此时 `Hit` 为 false，参数无意义）。
 */
struct BpxLLIntersect2dResult
{
    bool Hit = false;
    bool Collinear = false;
    BpxPoint2d Point = BpxPoint2d(0.0, 0.0);
    double Parameter1 = 0.0;
    double Parameter2 = 0.0;
};

/**
 * @brief 二维线段求交算法（类名 = 文件名）
 * @details 唯一入口 `Intersect`；数据载体是文件内的 `BpxLLIntersect2dResult`。
 */
class BpxLLIntersect2dAlgo final
{
public:
    /**
     * @brief 二维线段 / 直线求交
     * @param a0 a1 第一条线段
     * @param b0 b1 第二条线段
     * @param tolerance 判定平行与共线的绝对长度容差
     * @param asSegments true 时超出 [0,1] 的参数算未命中；false 时按无限长直线求交
     * @return 交点、两侧参数与共线标记
     */
    static BpxLLIntersect2dResult Intersect(
        const BpxPoint2d& a0,
        const BpxPoint2d& a1,
        const BpxPoint2d& b0,
        const BpxPoint2d& b1,
        double tolerance = BpxDefaultLinearTolerance,
        bool asSegments = true);
};

}  // namespace BpxNsAlgorithms
#endif  // BPX_ALGORITHMS_LLINTERSECT2DALGO_H_INCLUDED
