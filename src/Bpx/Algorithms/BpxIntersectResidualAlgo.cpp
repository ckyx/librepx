/**
 * @file    BpxIntersectResidualAlgo.cpp
 * @brief   求交残差校验实现
 * @ingroup Algorithms
 */
#include "BpxIntersectResidualAlgo.h"

#include "BpxMath.h"

#include <algorithm>
#include <cmath>
#include "BpxNs.h"

namespace BpxNsAlgorithms
{

BpxIntersectResidual BpxIntersectResidualAlgo::Evaluate(
    const BpxSurface3d& first,
    const BpxSurface3d& second,
    const BpxPoint3d& point,
    const BpxTolerance& tolerance)
{
    BpxIntersectResidual residual;
    residual.Point = point;

    if (!BpxNsMath::IsFinite(point))
        return residual;

    const BpxSurfacePointProjection projectionA =
        BpxIntersectSupportAlgo::ProjectPoint(first, point, tolerance);
    const BpxSurfacePointProjection projectionB =
        BpxIntersectSupportAlgo::ProjectPoint(second, point, tolerance);

    if (!projectionA.Valid || !projectionB.Valid)
        return residual;

    residual.U = projectionA.U;
    residual.V = projectionA.V;
    residual.S = projectionB.U;
    residual.T = projectionB.V;
    residual.DistanceA = projectionA.Distance;
    residual.DistanceB = projectionB.Distance;

    // 法向夹角：两个单位法向的点积，取绝对值后折到 0..π/2。
    // 曲面的 Normal 已归一化，但数值分支可能带 1e-15 级偏差，这里再归一化一次。
    const BpxVector3d normalA = first.Normal(projectionA.U, projectionA.V).Normalized();
    const BpxVector3d normalB = second.Normal(projectionB.U, projectionB.V).Normalized();

    if (BpxNsMath::IsFinite(normalA) && BpxNsMath::IsFinite(normalB))
    {
        double cosine = BpxNsMath::Dot(normalA, normalB);
        cosine = BpxNsMath::Clamp(cosine, -1.0, 1.0);
        residual.NormalCos = cosine;
        residual.NormalAngle = std::acos(std::min(1.0, std::abs(cosine)));
    }

    residual.Valid = true;
    return residual;
}
}  // namespace BpxNsAlgorithms

