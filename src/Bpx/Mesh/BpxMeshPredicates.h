/**
 * @file BpxMeshPredicates.h
 * @brief 2D 多边形谓词与数值容差
 */
#ifndef BPX_MESH_PREDICATES_H_INCLUDED
#define BPX_MESH_PREDICATES_H_INCLUDED

#include "BpxMeshTypes.h"

#include <vector>

namespace bpx::mesh::detail
{
double Cross2(const Point2d& a, const Point2d& b, const Point2d& c);
double SignedArea(const std::vector<Point2d>& polygon);
bool PointInTriangle(const Point2d& p,
                     const Point2d& a,
                     const Point2d& b,
                     const Point2d& c,
                     double eps);
bool PointOnSegment2d(const Point2d& p,
                      const Point2d& a,
                      const Point2d& b,
                      double eps);
int Orientation2d(const Point2d& a,
                  const Point2d& b,
                  const Point2d& c,
                  double eps);
bool SegmentsIntersect(const Point2d& a,
                       const Point2d& b,
                       const Point2d& c,
                       const Point2d& d,
                       double eps);
bool IsSimplePolygon(const std::vector<Point2d>& p, double eps);

/**
 * @brief 四点共圆判定
 * @param a,b,c 逆时针排列的三个点
 * @param p 待判定点
 * @return 6×6 共圆行列式；>0 表示 p 在 a、b、c 的外接圆内（不做容差）
 */
double InCircle2d(const Point2d& a,
                  const Point2d& b,
                  const Point2d& c,
                  const Point2d& p);

/**
 * @brief 两条线段是否"真正相交"
 * @note 只判两对端点严格异侧，端点接触与共线重叠都算不相交。参数域里判
 *       "裁剪边穿过格线"要的正是不含接触的严格相交，否则格线端点会被
 *       反复算成穿过。
 */
bool SegmentsProperlyCross(const Point2d& a,
                           const Point2d& b,
                           const Point2d& c,
                           const Point2d& d);

/**
 * @brief 点是否落在环内（含边界，边界按 eps 判定）
 * @param ring 闭合环（首末点不要求重复）
 * @param x 待判定点 U 坐标
 * @param y 待判定点 V 坐标
 * @param eps 边界容差；落在边上按"在环内"处理
 * @note 射线法：环可自交，结果按奇偶规则；空环返回 false。
 */
bool PointInRing(const std::vector<Point2d>& ring,
                 double x,
                 double y,
                 double eps);

/// 由包围盒尺度得到长度/面积容差（保持原有公式）
double LengthEpsilon(double scale);
double AreaEpsilon(double scale);
}  // namespace bpx::mesh::detail

#endif  // BPX_MESH_PREDICATES_H_INCLUDED
