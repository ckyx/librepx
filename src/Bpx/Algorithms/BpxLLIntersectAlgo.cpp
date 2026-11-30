/**
 * @file    BpxLLIntersectAlgo.cpp
 * @brief   直线 × 直线求交实现
 * @ingroup Algorithms
 */
#include "BpxLLIntersectAlgo.h"

#include "BpxMath.h"

#include <algorithm>
#include <cmath>

BpxLLIntersectResult BpxLLIntersectAlgo::Intersect(
    const BpxLine3d& first,
    const BpxLine3d& second,
    const BpxTolerance& tolerance)
{
    BpxLLIntersectResult result;

    const BpxPoint3d& origin1 = first.Origin();
    const BpxPoint3d& origin2 = second.Origin();
    const BpxVector3d& direction1 = first.Direction();
    const BpxVector3d& direction2 = second.Direction();

    const double length1 = direction1.Length();
    const double length2 = direction2.Length();

    if (!BpxMath::IsFinite(origin1) || !BpxMath::IsFinite(origin2) ||
        !(length1 > BpxMath::kMinimumLength) ||
        !(length2 > BpxMath::kMinimumLength))
    {
        result.Status = BpxIntersectStatus::Degenerate;
        return result;
    }

    // Gram 矩阵系数；a、c 是方向平方长度，b 是方向点积
    const double a = BpxMath::Dot(direction1, direction1);
    const double b = BpxMath::Dot(direction1, direction2);
    const double c = BpxMath::Dot(direction2, direction2);

    // w = O2 - O1；d、e 是 w 在两个方向上的投影
    const BpxVector3d gap = BpxMath::VectorBetween(origin1, origin2);
    const double d = BpxMath::Dot(direction1, gap);
    const double e = BpxMath::Dot(direction2, gap);

    const double determinant = a * c - b * b;

    // 平行判据用无量纲量：det / (a·c) = sin²θ，θ 小于角度容差即视为平行
    const double sinSquared = determinant / (a * c);
    const double angleLimit = tolerance.angular;
    const bool parallel = !(sinSquared > angleLimit * angleLimit);

    if (parallel)
    {
        // 平行时最近点对在垂直于直线的方向上：
        // 先取 O2 在直线 1 上的垂足，再把这个点投到直线 2，两点才算「同一截面」。
        result.Parameter1 = d / a;
        result.Point1 = origin1 + direction1 * result.Parameter1;

        const BpxVector3d fromOrigin2 =
            BpxMath::VectorBetween(origin2, result.Point1);
        result.Parameter2 = BpxMath::Dot(direction2, fromOrigin2) / c;
        result.Point2 = origin2 + direction2 * result.Parameter2;

        const BpxVector3d offset = BpxMath::VectorBetween(result.Point1, result.Point2);
        result.Distance = offset.Length();
        result.Point = result.Point1;

        result.Status = result.Distance <= tolerance.linear
            ? BpxIntersectStatus::Coincident
            : BpxIntersectStatus::Parallel;
        return result;
    }

    // 最小二乘解：使 D1 ⊥ r 且 D2 ⊥ r，r = P1 - P2
    result.Parameter1 = (c * d - b * e) / determinant;
    result.Parameter2 = (b * d - a * e) / determinant;

    result.Point1 = origin1 + direction1 * result.Parameter1;
    result.Point2 = origin2 + direction2 * result.Parameter2;

    const BpxVector3d offset = BpxMath::VectorBetween(result.Point1, result.Point2);
    result.Distance = offset.Length();

    const double midX = 0.5 * (result.Point1.X() + result.Point2.X());
    const double midY = 0.5 * (result.Point1.Y() + result.Point2.Y());
    const double midZ = 0.5 * (result.Point1.Z() + result.Point2.Z());

    result.Point = BpxPoint3d(midX, midY, midZ);

    result.Status = result.Distance <= tolerance.linear
        ? BpxIntersectStatus::Ok
        : BpxIntersectStatus::NoIntersection;

    return result;
}
