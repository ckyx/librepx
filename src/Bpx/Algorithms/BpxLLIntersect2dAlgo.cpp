/**
 * @file    BpxLLIntersect2dAlgo.cpp
 * @brief   二维线段求交实现（Cramer 法则 + 参数区间校验）
 * @ingroup Algorithms
 */
#include "BpxLLIntersect2dAlgo.h"

#include <algorithm>
#include <cmath>
#include "BpxNs.h"

namespace BpxNsAlgorithms
{

BpxLLIntersect2dResult BpxLLIntersect2dAlgo::Intersect(
    const BpxPoint2d& a0,
    const BpxPoint2d& a1,
    const BpxPoint2d& b0,
    const BpxPoint2d& b1,
    double tolerance,
    bool asSegments)
{
    BpxLLIntersect2dResult result;

    const double ax = a1.U() - a0.U();
    const double ay = a1.V() - a0.V();
    const double bx = b1.U() - b0.U();
    const double by = b1.V() - b0.V();

    const double wx = b0.U() - a0.U();
    const double wy = b0.V() - a0.V();

    // det = cross(a, b) = ax*by - ay*bx
    const double determinant = ax * by - ay * bx;

    const double aLength = std::hypot(ax, ay);
    const double bLength = std::hypot(bx, by);

    if (!(aLength > 0.0) || !(bLength > 0.0))
    {
        // 退化段：两条都退化且重合才算共线，其余按未命中
        if (!(aLength > 0.0) && !(bLength > 0.0) &&
            std::hypot(b0.U() - a0.U(), b0.V() - a0.V()) <= tolerance)
        {
            result.Collinear = true;
        }

        return result;
    }

    // 平行判据用「叉积 / 两段长度」= sinθ，避免尺度相关的绝对阈值
    const double sine = determinant / (aLength * bLength);

    if (std::abs(sine) <= tolerance / std::max(aLength, bLength))
    {
        // 平行：再看 B 的起点是否落在 A 所在直线上（叉积幅值 / |a| = 点线距）
        const double offsetDistance = std::abs(ax * wy - ay * wx) / aLength;

        if (offsetDistance <= tolerance)
            result.Collinear = true;

        return result;
    }

    // Cramer：s = cross(w, b) / det，t = cross(w, a) / det
    const double parameterA = (wx * by - wy * bx) / determinant;
    const double parameterB = (wx * ay - wy * ax) / determinant;

    const double parameterTolerance =
        tolerance / std::max(aLength, bLength);

    if (asSegments &&
        (parameterA < -parameterTolerance || parameterA > 1.0 + parameterTolerance ||
         parameterB < -parameterTolerance || parameterB > 1.0 + parameterTolerance))
    {
        return result;
    }

    result.Hit = true;
    result.Parameter1 = parameterA;
    result.Parameter2 = parameterB;
    result.Point = BpxPoint2d(a0.U() + ax * parameterA,
                              a0.V() + ay * parameterA);
    return result;
}
}  // namespace BpxNsAlgorithms

