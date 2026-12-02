/**
 * @file  BpxPolygon2d.h
 * @brief 二维闭合折线的纯几何算法（面积、朝向、点内测试、线段相交、周长参数）
 * @ingroup Math
 *
 * @details
 *   参数域裁剪、孔环收口、阶梯环缝合都会反复问这几件事：环是逆时针还是顺时针、
 *   (u,v) 点在不在环内、两条线段有没有真正相交、环上每个顶点在周长上的位置。
 *   这些只跟 (u, v) 坐标有关，与网格数据结构无关，所以统一收在 Math 层，网格
 *   侧不再各写一份。约定：输入折线按存储顺序首尾相连，不重复末点。
 */
#ifndef BPX_MATH_POLYGON2D_H_INCLUDED
#define BPX_MATH_POLYGON2D_H_INCLUDED

#include "BpxPoint2d.h"

#include <cstddef>
#include <vector>
#include "BpxNs.h"

namespace BpxNsMath
{

/// 多边形有向面积（逆时针为正；顺时针为负）
double SignedArea(const std::vector<BpxPoint2d>& polygon) noexcept;

/// 多边形是否为逆时针走向
bool IsCounterClockwise(const std::vector<BpxPoint2d>& polygon) noexcept;

/**
 * @brief 点是否落在多边形内部（奇偶规则）
 * @note  恰好落在边上的点算内部；多边形顶点数少于 3 时返回 false。
 */
bool PointInside(const std::vector<BpxPoint2d>& polygon,
                 const BpxPoint2d& point) noexcept;

/**
 * @brief 两条线段是否严格相交
 * @note  端点落在另一条线段上、两条线段共线重叠，都返回 false。
 */
bool SegmentsCross(const BpxPoint2d& a0,
                   const BpxPoint2d& a1,
                   const BpxPoint2d& b0,
                   const BpxPoint2d& b1) noexcept;

/**
 * @brief 归一化周长参数
 * @return 长度为 n+1 的数组：第 i 项是第 i 个顶点累计弧长占周长的比例，
 *         末项固定为 1.0（等于首点位置）。周长为 0 时返回全 0 并补 1.0。
 */
std::vector<double> NormalizedPerimeterParams(
    const std::vector<BpxPoint2d>& polygon);

/// 把环反向（顶点顺序倒转）
void ReverseLoop(std::vector<BpxPoint2d>& polygon) noexcept;

}  // namespace BpxNsMath
#endif  // BPX_MATH_POLYGON2D_H_INCLUDED
