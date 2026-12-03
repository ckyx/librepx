#include "BpxSSIAlgo.h"

#include "BpxCircle3d.h"
#include "BpxCylinderSurface.h"
#include "BpxEllipse3d.h"
#include "BpxLine3d.h"
#include "BpxMath.h"
#include "BpxPlaneSurface.h"
#include "BpxSphereSurface.h"

#include <cmath>
#include <cstddef>
#include "BpxNs.h"

namespace BpxNsAlgorithms
{

namespace
{

double DotPoint(const BpxVector3d& direction, const BpxPoint3d& point)
{
    return BpxNsMath::Dot(direction, BpxVector3d(point.X(), point.Y(), point.Z()));
}

BpxVector3d Perpendicular(const BpxVector3d& normal)
{
    const BpxVector3d helper = std::fabs(normal.X()) < 0.6
        ? BpxVector3d(1.0, 0.0, 0.0)
        : BpxVector3d(0.0, 1.0, 0.0);

    return normal.Cross(helper).Normalized();
}

BpxSSIResult MakeResult(BpxStatus status)
{
    BpxSSIResult result;
    result.Status = status;
    return result;
}

void AppendCurve(
    BpxSSIResult& result,
    BpxHandle<BpxCurve3d> curve,
    bool closed)
{
    BpxIntersectCurve entry;
    entry.Curve = curve;
    entry.Closed = closed;
    result.Curves.push_back(entry);
}

BpxSSIResult CoincidentResult()
{
    BpxSSIResult result;
    result.Coincident = true;
    return result;
}

/// 平面 × 平面 → 直线；重合时 Coincident
BpxSSIResult IntersectPlanes(
    const BpxPlaneSurface& first,
    const BpxPlaneSurface& second,
    double eps)
{
    const BpxVector3d n1 = first.NormalDirection();
    const BpxVector3d n2 = second.NormalDirection();

    const BpxVector3d direction = n1.Cross(n2);

    if (direction.Length() <= eps)
    {
        const double offset1 = first.NormalDirection().X() * first.Origin().X()
            + first.NormalDirection().Y() * first.Origin().Y()
            + first.NormalDirection().Z() * first.Origin().Z();
        const double offset2 = n2.X() * second.Origin().X()
            + n2.Y() * second.Origin().Y()
            + n2.Z() * second.Origin().Z();

        // 平行：偏移相同即整张面重合，否则永不相交
        if (std::fabs(offset1 - offset2) <= eps)
        {
            return CoincidentResult();
        }

        return MakeResult(BpxStatus::Ok);
    }

    const double c = BpxNsMath::Dot(n1, n2);
    const double b1 = DotPoint(n1, first.Origin());
    const double b2 = DotPoint(n2, second.Origin());
    const double determinant = 1.0 - c * c;

    const BpxPoint3d point(
        ((b1 - b2 * c) / determinant) * n1.X() + ((b2 - b1 * c) / determinant) * n2.X(),
        ((b1 - b2 * c) / determinant) * n1.Y() + ((b2 - b1 * c) / determinant) * n2.Y(),
        ((b1 - b2 * c) / determinant) * n1.Z() + ((b2 - b1 * c) / determinant) * n2.Z());

    BpxSSIResult result;
    AppendCurve(result, BpxMakeHandle<BpxLine3d>(point, direction), false);
    return result;
}

/// 平面 × 圆柱：斜交椭圆 / 正交圆 / 轴线平行时两条母线
BpxSSIResult IntersectPlaneCylinder(
    const BpxPlaneSurface& plane,
    const BpxCylinderSurface& cylinder,
    double eps)
{
    const BpxVector3d normal = plane.NormalDirection();
    const BpxVector3d axis = cylinder.AxisDirection();
    const double radius = cylinder.Radius();

    const double offset = DotPoint(normal, plane.Origin());
    const double cosine = BpxNsMath::Dot(normal, axis);

    if (std::fabs(cosine) <= eps)
    {
        // 轴线平行于平面：截面是两条母线（相切一条，远了没有）
        const double distance = DotPoint(normal, cylinder.Origin()) - offset;
        const double absoluteDistance = std::fabs(distance);

        if (absoluteDistance > radius + eps)
        {
            return MakeResult(BpxStatus::Ok);
        }

        BpxSSIResult result;

        const BpxPoint3d footprint = cylinder.Origin() - normal * distance;
        const BpxVector3d across = normal.Cross(axis).Normalized();
        const double tangent = radius * radius - absoluteDistance * absoluteDistance;
        const double halfSpan = tangent > 0.0 ? std::sqrt(tangent) : 0.0;

        AppendCurve(
            result,
            BpxMakeHandle<BpxLine3d>(footprint + across * halfSpan, axis),
            false);

        if (halfSpan > eps)
        {
            AppendCurve(
                result,
                BpxMakeHandle<BpxLine3d>(footprint - across * halfSpan, axis),
                false);
        }

        return result;
    }

    const double axisParameter =
        (offset - DotPoint(normal, cylinder.Origin())) / cosine;

    const BpxPoint3d center = cylinder.Origin() + axis * axisParameter;

    BpxSSIResult result;

    if (std::fabs(std::fabs(cosine) - 1.0) <= eps)
    {
        // 正交：圆，参考方向取平面内任一垂直于法向的方向
        AppendCurve(
            result,
            BpxMakeHandle<BpxCircle3d>(
                center, normal, Perpendicular(normal), radius),
            true);
        return result;
    }

    const BpxVector3d majorDirection =
        (axis - normal * cosine).Normalized();
    const BpxVector3d minorDirection = normal.Cross(majorDirection);

    // 斜交：长轴沿轴线在平面内的投影，半轴 R/|cosθ| 与 R
    AppendCurve(
        result,
        BpxMakeHandle<BpxEllipse3d>(
            center, normal, majorDirection, radius / std::fabs(cosine), radius),
        true);

    return result;
}

/// 平面 × 球 → 圆
BpxSSIResult IntersectPlaneSphere(
    const BpxPlaneSurface& plane,
    const BpxSphereSurface& sphere,
    double eps)
{
    const BpxVector3d normal = plane.NormalDirection();
    const double offset = DotPoint(normal, plane.Origin());
    const double distance = DotPoint(normal, sphere.Center()) - offset;
    const double radius = sphere.Radius();

    if (std::fabs(distance) >= radius - eps)
    {
        return MakeResult(BpxStatus::Ok);
    }

    const double squared = radius * radius - distance * distance;
    const double circleRadius = std::sqrt(squared > 0.0 ? squared : 0.0);
    const BpxPoint3d center = sphere.Center() - normal * distance;

    BpxSSIResult result;
    AppendCurve(
        result,
        BpxMakeHandle<BpxCircle3d>(
            center, normal, Perpendicular(normal), circleRadius),
        true);
    return result;
}

/// 球 × 球 → 圆
BpxSSIResult IntersectSpheres(
    const BpxSphereSurface& first,
    const BpxSphereSurface& second,
    double eps)
{
    const BpxVector3d delta(
        second.Center().X() - first.Center().X(),
        second.Center().Y() - first.Center().Y(),
        second.Center().Z() - first.Center().Z());

    const double distance = delta.Length();
    const double radius1 = first.Radius();
    const double radius2 = second.Radius();

    if (distance <= eps)
    {
        return std::fabs(radius1 - radius2) <= eps
            ? CoincidentResult()
            : MakeResult(BpxStatus::Ok);
    }

    if (distance >= radius1 + radius2 - eps
        || distance <= std::fabs(radius1 - radius2) + eps)
    {
        return MakeResult(BpxStatus::Ok);
    }

    const BpxVector3d axis = delta * (1.0 / distance);
    const double along =
        (distance * distance + radius1 * radius1 - radius2 * radius2) / (2.0 * distance);
    const double squared = radius1 * radius1 - along * along;

    if (squared <= eps * eps)
    {
        return MakeResult(BpxStatus::Ok);
    }

    BpxSSIResult result;
    AppendCurve(
        result,
        BpxMakeHandle<BpxCircle3d>(
            first.Center() + axis * along,
            axis,
            Perpendicular(axis),
            std::sqrt(squared)),
        true);
    return result;
}

/// 圆柱 × 圆柱：同轴（轴线共线）视为曲面重合，其余无解析表达
BpxStatus ClassifyCylinders(
    const BpxCylinderSurface& first,
    const BpxCylinderSurface& second,
    double eps,
    bool& coincident)
{
    coincident = false;

    const BpxVector3d direction = first.AxisDirection().Cross(second.AxisDirection());
    if (direction.Length() > eps)
    {
        return BpxStatus::Unsupported;
    }

    const BpxVector3d delta(
        second.Origin().X() - first.Origin().X(),
        second.Origin().Y() - first.Origin().Y(),
        second.Origin().Z() - first.Origin().Z());

    const BpxVector3d across = delta - first.AxisDirection() * BpxNsMath::Dot(delta, first.AxisDirection());
    if (across.Length() > eps)
    {
        return BpxStatus::Unsupported;
    }

    coincident = true;
    return BpxStatus::Ok;
}

}  // namespace

BpxSSIResult BpxSSIAlgo::Intersect(
    const BpxSurface3d& first,
    const BpxSurface3d& second,
    double linearTolerance)
{
    const double eps = linearTolerance > 0.0 ? linearTolerance : 1e-9;

    const BpxPlaneSurface* planeA = dynamic_cast<const BpxPlaneSurface*>(&first);
    const BpxCylinderSurface* cylinderA = dynamic_cast<const BpxCylinderSurface*>(&first);
    const BpxSphereSurface* sphereA = dynamic_cast<const BpxSphereSurface*>(&first);

    const BpxPlaneSurface* planeB = dynamic_cast<const BpxPlaneSurface*>(&second);
    const BpxCylinderSurface* cylinderB = dynamic_cast<const BpxCylinderSurface*>(&second);
    const BpxSphereSurface* sphereB = dynamic_cast<const BpxSphereSurface*>(&second);

    if (planeA != nullptr && planeB != nullptr)
    {
        return IntersectPlanes(*planeA, *planeB, eps);
    }

    if (planeA != nullptr && cylinderB != nullptr)
    {
        return IntersectPlaneCylinder(*planeA, *cylinderB, eps);
    }

    if (cylinderA != nullptr && planeB != nullptr)
    {
        return IntersectPlaneCylinder(*planeB, *cylinderA, eps);
    }

    if (planeA != nullptr && sphereB != nullptr)
    {
        return IntersectPlaneSphere(*planeA, *sphereB, eps);
    }

    if (sphereA != nullptr && planeB != nullptr)
    {
        return IntersectPlaneSphere(*planeB, *sphereA, eps);
    }

    if (sphereA != nullptr && sphereB != nullptr)
    {
        return IntersectSpheres(*sphereA, *sphereB, eps);
    }

    if (cylinderA != nullptr && cylinderB != nullptr)
    {
        bool coincident = false;
        const BpxStatus status =
            ClassifyCylinders(*cylinderA, *cylinderB, eps, coincident);

        if (status != BpxStatus::Ok)
        {
            return MakeResult(status);
        }

        return coincident ? CoincidentResult() : MakeResult(BpxStatus::Ok);
    }

    return MakeResult(BpxStatus::Unsupported);
}

}  // namespace BpxNsAlgorithms
