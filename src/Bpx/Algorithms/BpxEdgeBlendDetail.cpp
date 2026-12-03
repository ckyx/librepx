/**
 * @file    BpxEdgeBlendDetail.cpp
 * @brief   圆角/倒角共用的平面棱边处理细节实现
 * @ingroup Algorithms
 */

#include "BpxEdgeBlendDetail.h"

#include "BpxFaceTrimAlgo.h"
#include "BpxMath.h"
#include "BpxTpCoEdge.h"
#include "BpxTpCompound.h"
#include "BpxTpShell.h"
#include "BpxTpSolid.h"
#include "BpxTpWire.h"

#include <cmath>
#include <cstddef>
#include "BpxNs.h"

namespace BpxNsAlgorithmsDetail
{
using namespace BpxNsFoundation;
using namespace BpxNsMath;
using namespace BpxNsGeometry;
using namespace BpxNsShape;
using namespace BpxNsTopology;

bool ResolvePlanarFace(const BpxTpFace& face, BpxPlanarFaceFrame& frame)
{
    const BpxPlaneSurface* plane =
        dynamic_cast<const BpxPlaneSurface*>(&face.Surface());

    if (plane == nullptr)
    {
        return false;
    }

    frame.Plane = plane;
    frame.Normal = plane->NormalDirection();

    if (face.Orientation() == BpxOrientation::Reversed)
    {
        frame.Normal = frame.Normal * -1.0;
    }

    return true;
}

BpxPoint2d ToUv(const BpxPlaneSurface& plane, const BpxPoint3d& point)
{
    const BpxVector3d offset(
        point.X() - plane.Origin().X(),
        point.Y() - plane.Origin().Y(),
        point.Z() - plane.Origin().Z());

    return BpxPoint2d(
        Dot(offset, plane.UDirection()),
        Dot(offset, plane.VDirection()));
}

BpxPoint3d To3d(const BpxPlaneSurface& plane, const BpxPoint2d& point)
{
    return plane.Origin()
        + plane.UDirection() * point.U()
        + plane.VDirection() * point.V();
}

BpxPoint3d FaceCentroid(const BpxTpFace& face)
{
    const BpxTpWire& wire = face.OuterWire();

    double sx = 0.0;
    double sy = 0.0;
    double sz = 0.0;
    std::size_t count = 0;

    for (std::size_t i = 0; i < wire.CoEdgeCount(); ++i)
    {
        const BpxTpEdge& edge = wire.GetCoEdge(i).GetEdge();
        const BpxCurve3d& curve = edge.Curve();

        const double first = edge.FirstParameter();
        const double last = edge.LastParameter();

        for (int k = 0; k < 8; ++k)
        {
            const BpxPoint3d sample = curve.Value(
                first + (last - first) * (static_cast<double>(k) / 8.0));

            sx += sample.X();
            sy += sample.Y();
            sz += sample.Z();
            ++count;
        }
    }

    if (count == 0)
    {
        return BpxPoint3d(0.0, 0.0, 0.0);
    }

    return BpxPoint3d(sx / static_cast<double>(count),
                      sy / static_cast<double>(count),
                      sz / static_cast<double>(count));
}

double WrapAngle(double angle)
{
    while (angle <= -kPi)
    {
        angle += 2.0 * kPi;
    }
    while (angle > kPi)
    {
        angle -= 2.0 * kPi;
    }
    return angle;
}

double AngleBetween(const BpxVector3d& a, const BpxVector3d& b)
{
    return std::atan2(a.Cross(b).Length(), Dot(a, b));
}

double DistanceToLine(
    const BpxPoint3d& point,
    const BpxPoint3d& origin,
    const BpxVector3d& direction)
{
    const BpxVector3d offset(
        point.X() - origin.X(),
        point.Y() - origin.Y(),
        point.Z() - origin.Z());

    return (offset - direction * Dot(offset, direction)).Length();
}

BpxResult<BpxShape> CutFaceByLine(
    const BpxTpFace& face,
    const BpxPlanarFaceFrame& frame,
    const BpxPoint2d& pointUv,
    const BpxPoint2d& directionUv,
    double linearTolerance)
{
    const BpxPlaneSurface& plane = *frame.Plane;
    const BpxTpWire& wire = face.OuterWire();

    double bestMin = 0.0;
    double bestMax = 0.0;
    BpxPoint3d minPoint(0.0, 0.0, 0.0);
    BpxPoint3d maxPoint(0.0, 0.0, 0.0);
    bool hasMin = false;
    bool hasMax = false;

    const double lengthSquared =
        directionUv.U() * directionUv.U() + directionUv.V() * directionUv.V();

    if (!(lengthSquared > linearTolerance * linearTolerance))
    {
        return BpxFail<BpxShape>(BpxStatus::Unsupported);
    }

    for (std::size_t i = 0; i < wire.CoEdgeCount(); ++i)
    {
        const BpxTpEdge& edge = wire.GetCoEdge(i).GetEdge();

        const BpxPoint2d a =
            ToUv(plane, edge.Curve().Value(edge.FirstParameter()));
        const BpxPoint2d b =
            ToUv(plane, edge.Curve().Value(edge.LastParameter()));

        const double du = b.U() - a.U();
        const double dv = b.V() - a.V();

        // q + s * dir = a + t * (b - a)
        const double denominator = directionUv.U() * dv - directionUv.V() * du;

        if (std::fabs(denominator) <= linearTolerance)
        {
            continue;
        }

        const double offsetU = a.U() - pointUv.U();
        const double offsetV = a.V() - pointUv.V();

        const double s =
            (offsetU * dv - offsetV * du) / denominator;
        const double t =
            (offsetU * directionUv.V() - offsetV * directionUv.U()) / denominator;

        if (t < -linearTolerance || t > 1.0 + linearTolerance)
        {
            continue;
        }

        const BpxPoint3d hit = To3d(plane, BpxPoint2d(
            pointUv.U() + directionUv.U() * s,
            pointUv.V() + directionUv.V() * s));

        if (!hasMin || s < bestMin)
        {
            bestMin = s;
            minPoint = hit;
            hasMin = true;
        }

        if (!hasMax || s > bestMax)
        {
            bestMax = s;
            maxPoint = hit;
            hasMax = true;
        }
    }

    if (!hasMin || !hasMax || bestMax - bestMin <= linearTolerance)
    {
        return BpxFail<BpxShape>(BpxStatus::Unsupported);
    }

    return BpxFaceTrimAlgo::SplitBySegment(
        face, minPoint, maxPoint, linearTolerance);
}

BpxResult<BpxTpShape*> KeepFarPiece(
    const BpxTpCompound& pieces,
    const BpxPoint3d& edgeOrigin,
    const BpxVector3d& edgeDirection,
    double linearTolerance)
{
    if (pieces.ShapeCount() != 2)
    {
        return BpxFail<BpxTpShape*>(BpxStatus::InvalidTopology);
    }

    const BpxTpFace& first = static_cast<const BpxTpFace&>(pieces.GetShape(0));
    const BpxTpFace& second = static_cast<const BpxTpFace&>(pieces.GetShape(1));

    const double firstDistance =
        DistanceToLine(FaceCentroid(first), edgeOrigin, edgeDirection);
    const double secondDistance =
        DistanceToLine(FaceCentroid(second), edgeOrigin, edgeDirection);

    if (std::fabs(firstDistance - secondDistance) <= linearTolerance)
    {
        return BpxFail<BpxTpShape*>(BpxStatus::Unsupported);
    }

    const BpxTpShape* kept = firstDistance > secondDistance
        ? static_cast<const BpxTpShape*>(&first)
        : static_cast<const BpxTpShape*>(&second);

    return BpxOk(const_cast<BpxTpShape*>(kept));
}

BpxTpEdge* FindEdgeByEndpoints(
    const BpxTpFace& face,
    const BpxPoint3d& start,
    const BpxPoint3d& end,
    double linearTolerance)
{
    const BpxTpWire& wire = face.OuterWire();
    const double tolerance = linearTolerance * linearTolerance;

    for (std::size_t i = 0; i < wire.CoEdgeCount(); ++i)
    {
        BpxTpEdge& edge = const_cast<BpxTpEdge&>(wire.GetCoEdge(i).GetEdge());

        const BpxPoint3d edgeStart = edge.Curve().Value(edge.FirstParameter());
        const BpxPoint3d edgeEnd = edge.Curve().Value(edge.LastParameter());

        if (edgeStart.Distance2(start) <= tolerance
            && edgeEnd.Distance2(end) <= tolerance)
        {
            return &edge;
        }

        if (edgeStart.Distance2(end) <= tolerance
            && edgeEnd.Distance2(start) <= tolerance)
        {
            return &edge;
        }
    }

    return nullptr;
}

BpxPoint3d ShiftToEnd(
    const BpxPoint3d& point,
    const BpxPoint3d& start,
    const BpxPoint3d& end)
{
    return BpxPoint3d(point.X() + (end.X() - start.X()),
                      point.Y() + (end.Y() - start.Y()),
                      point.Z() + (end.Z() - start.Z()));
}

namespace
{

bool WireUsesEdge(const BpxTpWire& wire, const BpxTpEdge& edge)
{
    const std::size_t count = wire.CoEdgeCount();

    for (std::size_t i = 0; i < count; ++i)
    {
        if (wire.GetCoEdge(i).GetEdge().IsSame(edge))
        {
            return true;
        }
    }

    return false;
}

bool FaceUsesEdge(const BpxTpFace& face, const BpxTpEdge& edge)
{
    if (WireUsesEdge(face.OuterWire(), edge))
    {
        return true;
    }

    const std::size_t innerCount = face.InnerWireCount();

    for (std::size_t i = 0; i < innerCount; ++i)
    {
        if (WireUsesEdge(face.GetInnerWire(i), edge))
        {
            return true;
        }
    }

    return false;
}

void CollectFacesUsingEdge(
    const BpxTpShape& shape,
    const BpxTpEdge& edge,
    std::vector<const BpxTpFace*>& faces)
{
    switch (shape.ShapeType())
    {
    case BpxShapeType::Face:
    {
        const BpxTpFace& face = static_cast<const BpxTpFace&>(shape);

        if (FaceUsesEdge(face, edge))
        {
            faces.push_back(&face);
        }
        break;
    }
    case BpxShapeType::Shell:
    {
        const BpxTpShell& shell = static_cast<const BpxTpShell&>(shape);

        for (std::size_t i = 0; i < shell.FaceCount(); ++i)
        {
            CollectFacesUsingEdge(shell.GetFace(i), edge, faces);
        }
        break;
    }
    case BpxShapeType::Solid:
    {
        const BpxTpSolid& solid = static_cast<const BpxTpSolid&>(shape);

        CollectFacesUsingEdge(solid.OuterShell(), edge, faces);

        for (std::size_t i = 0; i < solid.InnerShellCount(); ++i)
        {
            CollectFacesUsingEdge(solid.GetInnerShell(i), edge, faces);
        }
        break;
    }
    case BpxShapeType::Compound:
    {
        const BpxTpCompound& compound =
            static_cast<const BpxTpCompound&>(shape);

        for (std::size_t i = 0; i < compound.ShapeCount(); ++i)
        {
            CollectFacesUsingEdge(compound.GetShape(i), edge, faces);
        }
        break;
    }
    default:
        break;
    }
}

}  // namespace

std::vector<const BpxTpFace*> FacesUsingEdge(
    const BpxShape& shape,
    const BpxTpEdge& edge)
{
    std::vector<const BpxTpFace*> faces;

    if (!shape.IsNull() && shape.Get() != nullptr)
    {
        CollectFacesUsingEdge(*shape.Get(), edge, faces);
    }

    return faces;
}

}  // namespace BpxNsAlgorithmsDetail
