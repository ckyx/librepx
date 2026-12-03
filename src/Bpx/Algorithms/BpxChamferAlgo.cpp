/**
 * @file    BpxChamferAlgo.cpp
 * @brief   平面面 × 平面面凸棱等距倒角（精确平面过渡面）
 * @ingroup Algorithms
 */

#include "BpxChamferAlgo.h"

#include "BpxEdgeBlendDetail.h"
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
using BpxNsAlgorithmsDetail::kPi;

BpxResult<BpxShape> BpxChamferAlgo::ChamferEdge(
    const BpxTpFace& first,
    const BpxTpFace& second,
    const BpxTpEdge& edge,
    double distance,
    double linearTolerance)
{
    const double eps = linearTolerance > 0.0 ? linearTolerance : 1e-9;

    if (!(distance > eps))
    {
        return BpxFail<BpxShape>(BpxStatus::InvalidInput);
    }

    BpxPlanarFaceFrame firstPlane;
    BpxPlanarFaceFrame secondPlane;

    if (!ResolvePlanarFace(first, firstPlane)
        || !ResolvePlanarFace(second, secondPlane))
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

    // 两张面各退开 distance，得到两条平行切线
    const BpxPoint3d tangentFirst(
        start.X() + firstInward.X() * distance,
        start.Y() + firstInward.Y() * distance,
        start.Z() + firstInward.Z() * distance);

    const BpxPoint3d tangentSecond(
        start.X() + secondInward.X() * distance,
        start.Y() + secondInward.Y() * distance,
        start.Z() + secondInward.Z() * distance);

    const BpxPoint2d cutDirectionFirst(
        Dot(direction, firstPlane.Plane->UDirection()),
        Dot(direction, firstPlane.Plane->VDirection()));

    BpxResult<BpxShape> firstCut = CutFaceByLine(
        first, firstPlane, ToUv(*firstPlane.Plane, tangentFirst),
        cutDirectionFirst, eps);

    if (!firstCut.IsOk())
    {
        return BpxFail<BpxShape>(firstCut.Status());
    }

    const BpxPoint2d cutDirectionSecond(
        Dot(direction, secondPlane.Plane->UDirection()),
        Dot(direction, secondPlane.Plane->VDirection()));

    BpxResult<BpxShape> secondCut = CutFaceByLine(
        second, secondPlane, ToUv(*secondPlane.Plane, tangentSecond),
        cutDirectionSecond, eps);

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

    // 复用裁后片上已有的切线边
    BpxTpEdge* firstCutEdge = FindEdgeByEndpoints(
        *firstTrimmed, tangentFirstAtStart, tangentFirstAtEnd, eps);
    BpxTpEdge* secondCutEdge = FindEdgeByEndpoints(
        *secondTrimmed, tangentSecondAtStart, tangentSecondAtEnd, eps);

    if (firstCutEdge == nullptr || secondCutEdge == nullptr)
    {
        return BpxFail<BpxShape>(BpxStatus::InvalidTopology);
    }

    BpxTpVertex* const firstCutStart =
        const_cast<BpxTpVertex*>(&firstCutEdge->StartVertex());
    BpxTpVertex* const firstCutEnd =
        const_cast<BpxTpVertex*>(&firstCutEdge->EndVertex());

    BpxTpVertex* const secondCutStart =
        const_cast<BpxTpVertex*>(&secondCutEdge->StartVertex());
    BpxTpVertex* const secondCutEnd =
        const_cast<BpxTpVertex*>(&secondCutEdge->EndVertex());

    const bool firstForward =
        firstCutStart->Point().Distance2(tangentFirstAtStart) <= eps * eps;

    const bool secondForward =
        secondCutStart->Point().Distance2(tangentSecondAtStart) <= eps * eps;

    BpxTpVertex& vFirstStart = firstForward ? *firstCutStart : *firstCutEnd;
    BpxTpVertex& vFirstEnd = firstForward ? *firstCutEnd : *firstCutStart;
    BpxTpVertex& vSecondStart = secondForward ? *secondCutStart : *secondCutEnd;
    BpxTpVertex& vSecondEnd = secondForward ? *secondCutEnd : *secondCutStart;

    // 过渡平面：过两条切线，u 沿棱方向、v 沿「第一切线 → 第二切线」
    const BpxVector3d across(
        tangentSecond.X() - tangentFirst.X(),
        tangentSecond.Y() - tangentFirst.Y(),
        tangentSecond.Z() - tangentFirst.Z());

    const double acrossLength = across.Length();

    if (!(acrossLength > eps))
    {
        return BpxFail<BpxShape>(BpxStatus::Unsupported);
    }

    const BpxVector3d acrossDirection = across.Normalized();

    const BpxHandle<BpxPlaneSurface> chamferSurface =
        BpxMakeHandle<BpxPlaneSurface>(tangentFirst, direction, acrossDirection);

    // 面法向朝材料外侧：平面法向与两侧外法向之和同向时 Forward，否则 Reversed
    const BpxVector3d outward =
        Add(firstPlane.Normal, secondPlane.Normal).Normalized();

    const BpxOrientation orientation =
        Dot(chamferSurface->NormalDirection(), outward) >= 0.0
            ? BpxOrientation::Forward
            : BpxOrientation::Reversed;

    // 两条跨棱新直边（下端、上端），几何上是同一条直线的两段
    const BpxHandle<BpxLine3d> bottomLine = BpxMakeHandle<BpxLine3d>(
        tangentFirst, acrossDirection);

    const BpxPoint3d tangentFirstEndPoint =
        ShiftToEnd(tangentFirst, start, end);

    const BpxHandle<BpxLine3d> topLine = BpxMakeHandle<BpxLine3d>(
        tangentFirstEndPoint, acrossDirection);

    BpxTpEdge& bottomCross = storage.CreateEdge(
        bottomLine, vFirstStart, vSecondStart,
        0.0, acrossLength, BpxOrientation::Forward, eps);

    BpxTpEdge& topCross = storage.CreateEdge(
        topLine, vFirstEnd, vSecondEnd,
        0.0, acrossLength, BpxOrientation::Forward, eps);

    BpxTpWire& chamferWire = storage.CreateWire();

    // 第一张面的切线：v = 0，u 从 0 到 length
    chamferWire.AddCoEdge(storage.CreateCoEdge(
        *firstCutEdge,
        firstForward ? BpxOrientation::Forward : BpxOrientation::Reversed,
        BpxMakeHandle<BpxLine2d>(BpxPoint2d(0.0, 0.0), 1.0, 0.0)));

    // 上端跨棱边：u = length，v 从 0 到 acrossLength
    chamferWire.AddCoEdge(storage.CreateCoEdge(
        topCross, BpxOrientation::Forward,
        BpxMakeHandle<BpxLine2d>(
            BpxPoint2d(length, 0.0), 0.0, 1.0)));

    // 第二张面的切线：v = acrossLength，u 从 length 回 0
    chamferWire.AddCoEdge(storage.CreateCoEdge(
        *secondCutEdge,
        secondForward ? BpxOrientation::Reversed : BpxOrientation::Forward,
        BpxMakeHandle<BpxLine2d>(
            BpxPoint2d(length, acrossLength), -1.0, 0.0)));

    // 下端跨棱边：u = 0，v 从 acrossLength 回 0
    chamferWire.AddCoEdge(storage.CreateCoEdge(
        bottomCross, BpxOrientation::Reversed,
        BpxMakeHandle<BpxLine2d>(
            BpxPoint2d(0.0, acrossLength), 0.0, -1.0)));

    BpxTpFace& chamfer = storage.CreateFace(
        chamferSurface, chamferWire, orientation);

    BpxTpCompound& result = storage.CreateCompound();
    result.AddShape(*firstTrimmed);
    result.AddShape(*secondTrimmed);
    result.AddShape(chamfer);

    return BpxOk(BpxShape(BpxHandle<BpxTpGraph>(graph), &result));
}

}  // namespace BpxNsAlgorithms
