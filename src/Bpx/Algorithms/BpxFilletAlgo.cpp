/**
 * @file    BpxFilletAlgo.cpp
 * @brief   平面面 × 平面面凸棱等半径圆角（精确圆柱过渡面）
 * @ingroup Algorithms
 */

#include "BpxFilletAlgo.h"

#include "BpxEdgeBlendDetail.h"

#include "BpxCircle3d.h"
#include "BpxCylinderSurface.h"
#include "BpxFaceTrimAlgo.h"
#include "BpxLine2d.h"
#include "BpxLine3d.h"
#include "BpxMath.h"
#include "BpxPlaneSurface.h"
#include "BpxShapeRebuildAlgo.h"
#include "BpxTpCoEdge.h"
#include "BpxTpCompound.h"
#include "BpxTpGraph.h"
#include "BpxTpStorage.h"
#include "BpxTpWire.h"

#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <vector>
#include "BpxNs.h"

namespace BpxNsAlgorithms
{

using BpxNsAlgorithmsDetail::AngleBetween;
using BpxNsAlgorithmsDetail::BpxPlanarFaceFrame;
using BpxNsAlgorithmsDetail::CutFaceByLine;
using BpxNsAlgorithmsDetail::FaceCentroid;
using BpxNsAlgorithmsDetail::FindEdgeByEndpoints;
using BpxNsAlgorithmsDetail::KeepFarPiece;
using BpxNsAlgorithmsDetail::ResolvePlanarFace;
using BpxNsAlgorithmsDetail::ShiftToEnd;
using BpxNsAlgorithmsDetail::ToUv;
using BpxNsAlgorithmsDetail::WrapAngle;
using BpxNsAlgorithmsDetail::kPi;

BpxResult<BpxShape> BpxFilletAlgo::FilletEdge(
    const BpxTpFace& first,
    const BpxTpFace& second,
    const BpxTpEdge& edge,
    double radius,
    double linearTolerance)
{
    const double eps = linearTolerance > 0.0 ? linearTolerance : 1e-9;

    if (!(radius > eps))
    {
        return BpxFail<BpxShape>(BpxStatus::InvalidInput);
    }

    BpxPlanarFaceFrame firstPlane;
    BpxPlanarFaceFrame secondPlane;

    if (!ResolvePlanarFace(first, firstPlane) || !ResolvePlanarFace(second, secondPlane))
    {
        return BpxFail<BpxShape>(BpxStatus::Unsupported);
    }

    if (dynamic_cast<const BpxLine3d*>(&edge.Curve()) == nullptr)
    {
        return BpxFail<BpxShape>(BpxStatus::Unsupported);
    }

    const BpxPoint3d start = edge.StartVertex().Point();
    const BpxPoint3d end = edge.EndVertex().Point();

    const BpxVector3d axis(
        end.X() - start.X(), end.Y() - start.Y(), end.Z() - start.Z());
    const double length = axis.Length();

    if (!(length > eps))
    {
        return BpxFail<BpxShape>(BpxStatus::Unsupported);
    }

    const BpxVector3d direction = axis.Normalized();

    // 两张面各自「离开棱线」的面内方向
    const BpxPoint3d firstCentroid = FaceCentroid(first);
    const BpxPoint3d secondCentroid = FaceCentroid(second);

    const BpxVector3d firstOut(firstCentroid.X() - start.X(),
                               firstCentroid.Y() - start.Y(),
                               firstCentroid.Z() - start.Z());

    const BpxVector3d secondOut(secondCentroid.X() - start.X(),
                                secondCentroid.Y() - start.Y(),
                                secondCentroid.Z() - start.Z());

    const BpxVector3d firstInwardNormalized =
        firstOut - direction * Dot(firstOut, direction);
    const BpxVector3d secondInwardNormalized =
        secondOut - direction * Dot(secondOut, direction);

    if (!(firstInwardNormalized.Length() > eps)
        || !(secondInwardNormalized.Length() > eps))
    {
        return BpxFail<BpxShape>(BpxStatus::Unsupported);
    }

    const BpxVector3d firstInward = firstInwardNormalized.Normalized();
    const BpxVector3d secondInward = secondInwardNormalized.Normalized();

    const double dihedral = AngleBetween(firstInward, secondInward);

    // 只做凸棱：面内夹角必须严格小于 π
    if (!(dihedral > eps) || !(dihedral < kPi - eps))
    {
        return BpxFail<BpxShape>(BpxStatus::Unsupported);
    }

    const BpxVector3d bisector = Add(firstInward, secondInward).Normalized();

    const double halfSin = std::sin(dihedral * 0.5);
    const double halfTan = std::tan(dihedral * 0.5);

    if (!(halfSin > eps) || !(halfTan > eps))
    {
        return BpxFail<BpxShape>(BpxStatus::Unsupported);
    }

    const double centerDistance = radius / halfSin;

    const BpxPoint3d center(
        start.X() + bisector.X() * centerDistance,
        start.Y() + bisector.Y() * centerDistance,
        start.Z() + bisector.Z() * centerDistance);

    // 圆心投影到两张面，得到两个切点
    const BpxVector3d firstOffset(
        center.X() - firstPlane.Plane->Origin().X(),
        center.Y() - firstPlane.Plane->Origin().Y(),
        center.Z() - firstPlane.Plane->Origin().Z());

    const BpxVector3d secondOffset(
        center.X() - secondPlane.Plane->Origin().X(),
        center.Y() - secondPlane.Plane->Origin().Y(),
        center.Z() - secondPlane.Plane->Origin().Z());

    const BpxPoint3d tangentFirst =
        center - firstPlane.Normal * Dot(firstOffset, firstPlane.Normal);

    const BpxPoint3d tangentSecond =
        center - secondPlane.Normal * Dot(secondOffset, secondPlane.Normal);

    // 切线在两端各取一点（沿棱方向平移）

    const BpxPoint2d cutDirection2d(
        Dot(direction, firstPlane.Plane->UDirection()),
        Dot(direction, firstPlane.Plane->VDirection()));

    // 切掉两张面靠棱的一侧
    BpxResult<BpxShape> firstCut = CutFaceByLine(
        first, firstPlane, ToUv(*firstPlane.Plane, tangentFirst),
        cutDirection2d, eps);

    if (!firstCut.IsOk())
    {
        return BpxFail<BpxShape>(firstCut.Status());
    }

    const BpxPoint2d cutDirectionSecond2d(
        Dot(direction, secondPlane.Plane->UDirection()),
        Dot(direction, secondPlane.Plane->VDirection()));

    BpxResult<BpxShape> secondCut = CutFaceByLine(
        second, secondPlane, ToUv(*secondPlane.Plane, tangentSecond),
        cutDirectionSecond2d, eps);

    if (!secondCut.IsOk())
    {
        return BpxFail<BpxShape>(secondCut.Status());
    }

    const BpxTpCompound& firstPieces =
        *static_cast<const BpxTpCompound*>(firstCut.Value().Get());
    const BpxTpCompound& secondPieces =
        *static_cast<const BpxTpCompound*>(secondCut.Value().Get());

    BpxResult<BpxTpShape*> firstFar =
        KeepFarPiece(firstPieces, start, direction, eps);
    BpxResult<BpxTpShape*> secondFar =
        KeepFarPiece(secondPieces, start, direction, eps);

    if (!firstFar.IsOk() || !secondFar.IsOk())
    {
        return BpxFail<BpxShape>(BpxStatus::Unsupported);
    }

    // 统一重建到一张新图
    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();
    BpxTpStorage& storage = graph->Storage();

    BpxTpFace* firstTrimmed = nullptr;
    BpxTpFace* secondTrimmed = nullptr;

    try
    {
        firstTrimmed = &static_cast<BpxTpFace&>(
            BpxShapeRebuildAlgo::RebuildInto(storage, *firstFar.Value(), eps));
        secondTrimmed = &static_cast<BpxTpFace&>(
            BpxShapeRebuildAlgo::RebuildInto(storage, *secondFar.Value(), eps));
    }
    catch (const std::invalid_argument&)
    {
        return BpxFail<BpxShape>(BpxStatus::Unsupported);
    }

    const BpxPoint3d tangentFirstAtStart = tangentFirst;
    const BpxPoint3d tangentFirstAtEnd = ShiftToEnd(tangentFirst, start, end);
    const BpxPoint3d tangentSecondAtStart = tangentSecond;
    const BpxPoint3d tangentSecondAtEnd = ShiftToEnd(tangentSecond, start, end);

    // 复用裁后片上已有的切线边，保证过渡面与裁后片共享同一条边
    BpxTpEdge* firstTangentEdge = FindEdgeByEndpoints(
        *firstTrimmed, tangentFirstAtStart, tangentFirstAtEnd, eps);
    BpxTpEdge* secondTangentEdge = FindEdgeByEndpoints(
        *secondTrimmed, tangentSecondAtStart, tangentSecondAtEnd, eps);

    if (firstTangentEdge == nullptr || secondTangentEdge == nullptr)
    {
        return BpxFail<BpxShape>(BpxStatus::InvalidTopology);
    }

    // 过渡面必须直接沿用裁后片上切线边的顶点，否则外环无法闭合
    BpxTpVertex* const firstEdgeStart =
        const_cast<BpxTpVertex*>(&firstTangentEdge->StartVertex());
    BpxTpVertex* const firstEdgeEnd =
        const_cast<BpxTpVertex*>(&firstTangentEdge->EndVertex());

    BpxTpVertex* const secondEdgeStart =
        const_cast<BpxTpVertex*>(&secondTangentEdge->StartVertex());
    BpxTpVertex* const secondEdgeEnd =
        const_cast<BpxTpVertex*>(&secondTangentEdge->EndVertex());

    const bool firstForward =
        firstEdgeStart->Point().Distance2(tangentFirstAtStart) <= eps * eps;

    const bool secondForward =
        secondEdgeStart->Point().Distance2(tangentSecondAtStart) <= eps * eps;

    BpxTpVertex& vFirstStart =
        firstForward ? *firstEdgeStart : *firstEdgeEnd;
    BpxTpVertex& vFirstEnd =
        firstForward ? *firstEdgeEnd : *firstEdgeStart;
    BpxTpVertex& vSecondStart =
        secondForward ? *secondEdgeStart : *secondEdgeEnd;
    BpxTpVertex& vSecondEnd =
        secondForward ? *secondEdgeEnd : *secondEdgeStart;

    // 过渡圆柱面：轴线 = 棱方向，原点 = 圆心
    const BpxHandle<BpxCylinderSurface> blendSurface =
        BpxMakeHandle<BpxCylinderSurface>(center, direction, radius);

    const BpxVector3d cylinderU = blendSurface->UDirection();
    const BpxVector3d cylinderV = blendSurface->VDirection();

    const auto cylinderAngle = [&](const BpxVector3d& radial) {
        return std::atan2(
            Dot(radial, cylinderV),
            Dot(radial, cylinderU));
    };

    const BpxVector3d radialFirst(
        tangentFirst.X() - center.X(),
        tangentFirst.Y() - center.Y(),
        tangentFirst.Z() - center.Z());

    const BpxVector3d radialSecond(
        tangentSecond.X() - center.X(),
        tangentSecond.Y() - center.Y(),
        tangentSecond.Z() - center.Z());

    const double angleFirst = cylinderAngle(radialFirst);
    const double angleSecond = cylinderAngle(radialSecond);

    // 过渡弧必须经过「材料外侧」：取两个法向之和的方向作为外侧参考
    const BpxVector3d outward = Add(firstPlane.Normal, secondPlane.Normal).Normalized();
    const double angleOutward = cylinderAngle(outward);

    const double shortSweep = WrapAngle(angleSecond - angleFirst);
    const double alongShort = WrapAngle(angleOutward - angleFirst);

    double sweep = 0.0;

    if (shortSweep > 0.0 && alongShort > 0.0 && alongShort < shortSweep)
    {
        sweep = shortSweep;
    }
    else if (shortSweep < 0.0 && alongShort < 0.0 && alongShort > shortSweep)
    {
        sweep = shortSweep;
    }
    else
    {
        sweep = shortSweep > 0.0 ? shortSweep - 2.0 * kPi
                                : shortSweep + 2.0 * kPi;
    }

    if (!(std::fabs(sweep) > eps))
    {
        return BpxFail<BpxShape>(BpxStatus::InvalidTopology);
    }

    // 圆弧的曲线方向按扫掠正负选择：正向用 +d 作轴，负向用 -d（此时角度取反）
    const double arcSweep = std::fabs(sweep);
    const BpxVector3d arcAxis = sweep >= 0.0 ? direction : direction * -1.0;
    const double firstArcParameter = sweep >= 0.0 ? angleFirst : -angleFirst;

    const BpxHandle<BpxCircle3d> bottomCircle = BpxMakeHandle<BpxCircle3d>(
        center, arcAxis, cylinderU, radius);

    const BpxPoint3d topCenter(center.X() + direction.X() * length,
                               center.Y() + direction.Y() * length,
                               center.Z() + direction.Z() * length);

    const BpxHandle<BpxCircle3d> topCircle = BpxMakeHandle<BpxCircle3d>(
        topCenter, arcAxis, cylinderU, radius);

    BpxTpEdge& bottomArc = storage.CreateEdge(
        bottomCircle, vFirstStart, vSecondStart,
        firstArcParameter, firstArcParameter + arcSweep,
        BpxOrientation::Forward, eps);

    BpxTpEdge& topArc = storage.CreateEdge(
        topCircle, vFirstEnd, vSecondEnd,
        firstArcParameter, firstArcParameter + arcSweep,
        BpxOrientation::Forward, eps);

    BpxTpWire& blendWire = storage.CreateWire();

    // 第一张面的切线：圆柱 u = angleFirst，v 从 0 到 length
    const double tangentU = angleFirst;
    const double tangentVSign = 1.0;
    const double angleSecondEnd = angleFirst + sweep;
    const double arcDotSign = sweep >= 0.0 ? 1.0 : -1.0;

    blendWire.AddCoEdge(storage.CreateCoEdge(
        *firstTangentEdge,
        firstForward ? BpxOrientation::Forward : BpxOrientation::Reversed,
        BpxMakeHandle<BpxLine2d>(
            BpxPoint2d(tangentU, 0.0), 0.0, tangentVSign / length)));

    blendWire.AddCoEdge(storage.CreateCoEdge(
        topArc, BpxOrientation::Forward,
        BpxMakeHandle<BpxLine2d>(
            BpxPoint2d(sweep >= 0.0 ? angleFirst : -angleFirst, length),
            arcDotSign, 0.0)));

    blendWire.AddCoEdge(storage.CreateCoEdge(
        *secondTangentEdge,
        secondForward ? BpxOrientation::Reversed : BpxOrientation::Forward,
        BpxMakeHandle<BpxLine2d>(
            BpxPoint2d(angleSecondEnd, length), 0.0, -tangentVSign / length)));

    blendWire.AddCoEdge(storage.CreateCoEdge(
        bottomArc, BpxOrientation::Reversed,
        BpxMakeHandle<BpxLine2d>(
            BpxPoint2d(angleSecondEnd, 0.0), -arcDotSign, 0.0)));

    BpxTpFace& blend = storage.CreateFace(
        blendSurface, blendWire, BpxOrientation::Forward);

    BpxTpCompound& result = storage.CreateCompound();
    result.AddShape(*firstTrimmed);
    result.AddShape(*secondTrimmed);
    result.AddShape(blend);

    return BpxOk(BpxShape(BpxHandle<BpxTpGraph>(graph), &result));
}

}  // namespace BpxNsAlgorithms
