#include <gtest/gtest.h>

#include "BpxChamferAlgo.h"
#include "BpxCircle3d.h"
#include "BpxCylinderSurface.h"
#include "BpxLine3d.h"
#include "BpxMath.h"
#include "BpxPlaneSurface.h"
#include "BpxTpCoEdge.h"
#include "BpxTpCompound.h"
#include "BpxTpEdge.h"
#include "BpxTpFace.h"
#include "BpxTpGraph.h"
#include "BpxTpStorage.h"
#include "BpxTpVertex.h"
#include "BpxTpWire.h"
#include "BpxVector3d.h"
#include "Support.h"

#include <cmath>
#include <cstdio>
#include <cstddef>
#include <vector>

namespace
{

using namespace BpxNsFoundation;
using namespace BpxNsGeometry;
using namespace BpxNsTopology;
using namespace BpxNsShape;
using namespace BpxNsAlgorithms;

using TestSupport::kLinearTolerance;
using TestSupport::MakePlanarFace;
using TestSupport::MakePolylineWire;

struct Corner
{
    BpxTpStorage Storage;
    BpxTpFace* First = nullptr;
    BpxTpFace* Second = nullptr;
    BpxTpEdge* Shared = nullptr;
};

/// 直角凸棱：两张 10×10 平面面共用沿 -y 的棱，(0,0,0) → (0,-10,0)
void BuildCorner(Corner& corner)
{
    corner.First = &MakePlanarFace(corner.Storage, {
        BpxPoint3d(0.0, 0.0, 0.0),
        BpxPoint3d(-10.0, 0.0, 0.0),
        BpxPoint3d(-10.0, -10.0, 0.0),
        BpxPoint3d(0.0, -10.0, 0.0)}, {});

    corner.Second = &MakePlanarFace(corner.Storage, {
        BpxPoint3d(0.0, 0.0, 0.0),
        BpxPoint3d(0.0, -10.0, 0.0),
        BpxPoint3d(0.0, -10.0, -10.0),
        BpxPoint3d(0.0, 0.0, -10.0)}, {});

    const BpxTpWire& wire = corner.First->OuterWire();

    for (std::size_t i = 0; i < wire.CoEdgeCount(); ++i)
    {
        BpxTpEdge& edge = const_cast<BpxTpEdge&>(wire.GetCoEdge(i).GetEdge());

        const BpxPoint3d start = edge.StartVertex().Point();
        const BpxPoint3d end = edge.EndVertex().Point();

        const bool matches =
            (start.Distance2(BpxPoint3d(0.0, 0.0, 0.0)) <= 1e-12
                && end.Distance2(BpxPoint3d(0.0, -10.0, 0.0)) <= 1e-12)
            || (start.Distance2(BpxPoint3d(0.0, -10.0, 0.0)) <= 1e-12
                && end.Distance2(BpxPoint3d(0.0, 0.0, 0.0)) <= 1e-12);

        if (matches)
        {
            corner.Shared = &edge;
            break;
        }
    }
}

const BpxTpFace& FaceOf(const BpxShape& shape, std::size_t index)
{
    const BpxTpCompound& compound =
        *static_cast<const BpxTpCompound*>(shape.Get());

    return static_cast<const BpxTpFace&>(compound.GetShape(index));
}

}  // namespace

TEST(BpxChamferAlgo, QuarterChamferProducesPlanarBlend)
{
    Corner corner;
    BuildCorner(corner);
    ASSERT_NE(corner.Shared, nullptr);

    const double distance = 3.0;
    BpxResult<BpxShape> result = BpxChamferAlgo::ChamferEdge(
        *corner.First, *corner.Second, *corner.Shared, distance, kLinearTolerance);

    ASSERT_TRUE(result.IsOk()) << BpxStatusMessage(result.Status());
    ASSERT_EQ(result.Value().ShapeType(), BpxShapeType::Compound);

    const BpxTpCompound& compound =
        *static_cast<const BpxTpCompound*>(result.Value().Get());
    ASSERT_EQ(compound.ShapeCount(), 3u);

    const BpxTpFace& chamfer = FaceOf(result.Value(), 2);
    const BpxPlaneSurface* plane =
        dynamic_cast<const BpxPlaneSurface*>(&chamfer.Surface());
    ASSERT_NE(plane, nullptr);

    // 过渡面过 (-3,0,0) 与 (0,0,-3)，法向为 (1,0,1)/√2
    const BpxPoint3d origin = plane->Origin();
    // 基点落在第一张面的切线上：x = -3、z = 0（y 取决于棱的存储方向）
    EXPECT_NEAR(origin.X(), -3.0, 1e-9);
    EXPECT_NEAR(origin.Z(), 0.0, 1e-9);

    const double inv = 1.0 / std::sqrt(2.0);
    const BpxVector3d normal = plane->NormalDirection();
    EXPECT_NEAR(std::fabs(normal.X()), inv, 1e-9);
    EXPECT_NEAR(normal.Y(), 0.0, 1e-9);
    EXPECT_NEAR(std::fabs(normal.Z()), inv, 1e-9);

    // 两个切点都在平面上
    const BpxVector3d offsetToFirst(
        -3.0 - origin.X(), 0.0 - origin.Y(), 0.0 - origin.Z());
    EXPECT_NEAR(BpxNsMath::Dot(offsetToFirst, normal), 0.0, 1e-9);

    const BpxVector3d offsetToSecond(
        0.0 - origin.X(), 0.0 - origin.Y(), -3.0 - origin.Z());
    EXPECT_NEAR(BpxNsMath::Dot(offsetToSecond, normal), 0.0, 1e-9);

    // 外环：两条切线 + 两条跨棱直线
    const BpxTpWire& wire = chamfer.OuterWire();
    ASSERT_EQ(wire.CoEdgeCount(), 4u);

    int lineCount = 0;

    for (std::size_t i = 0; i < wire.CoEdgeCount(); ++i)
    {
        if (dynamic_cast<const BpxLine3d*>(&wire.GetCoEdge(i).GetEdge().Curve())
            != nullptr)
        {
            ++lineCount;
        }
    }

    EXPECT_EQ(lineCount, 4);
}

TEST(BpxChamferAlgo, SmallDistanceKeepsPlanarBlend)
{
    Corner corner;
    BuildCorner(corner);
    ASSERT_NE(corner.Shared, nullptr);

    BpxResult<BpxShape> result = BpxChamferAlgo::ChamferEdge(
        *corner.First, *corner.Second, *corner.Shared, 0.5, kLinearTolerance);

    ASSERT_TRUE(result.IsOk()) << BpxStatusMessage(result.Status());

    const BpxPlaneSurface* plane =
        dynamic_cast<const BpxPlaneSurface*>(&FaceOf(result.Value(), 2).Surface());
    ASSERT_NE(plane, nullptr);

    EXPECT_NEAR(plane->Origin().X(), -0.5, 1e-9);
    EXPECT_NEAR(plane->Origin().Z(), 0.0, 1e-9);
}

TEST(BpxChamferAlgo, DistanceBeyondFaceSizeIsUnsupported)
{
    Corner corner;
    BuildCorner(corner);
    ASSERT_NE(corner.Shared, nullptr);

    BpxResult<BpxShape> result = BpxChamferAlgo::ChamferEdge(
        *corner.First, *corner.Second, *corner.Shared, 20.0, kLinearTolerance);

    EXPECT_FALSE(result.IsOk());
    EXPECT_EQ(result.Status(), BpxStatus::Unsupported);
}

TEST(BpxChamferAlgo, NonPositiveDistanceIsInvalidInput)
{
    Corner corner;
    BuildCorner(corner);
    ASSERT_NE(corner.Shared, nullptr);

    BpxResult<BpxShape> result = BpxChamferAlgo::ChamferEdge(
        *corner.First, *corner.Second, *corner.Shared, 0.0, kLinearTolerance);

    EXPECT_FALSE(result.IsOk());
    EXPECT_EQ(result.Status(), BpxStatus::InvalidInput);
}

TEST(BpxChamferAlgo, CurvedEdgeIsUnsupported)
{
    Corner corner;
    BuildCorner(corner);
    ASSERT_NE(corner.Shared, nullptr);

    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();
    BpxTpStorage& storage = graph->Storage();

    BpxTpVertex& start = storage.CreateVertex(BpxPoint3d(0.0, 0.0, 0.0));
    BpxTpVertex& end = storage.CreateVertex(BpxPoint3d(0.0, -10.0, 0.0));

    BpxHandle<BpxCircle3d> arc = BpxMakeHandle<BpxCircle3d>(
        BpxPoint3d(0.0, -5.0, 0.0),
        BpxVector3d(0.0, 0.0, 1.0),
        BpxVector3d(0.0, 1.0, 0.0),
        5.0);

    BpxTpEdge& curved = storage.CreateEdge(
        arc, start, end, 0.0, 3.141592653589793,
        BpxOrientation::Forward, kLinearTolerance);

    BpxResult<BpxShape> result = BpxChamferAlgo::ChamferEdge(
        *corner.First, *corner.Second, curved, 1.0, kLinearTolerance);

    EXPECT_FALSE(result.IsOk());
    EXPECT_EQ(result.Status(), BpxStatus::Unsupported);
}

TEST(BpxChamferAlgo, CurvedFaceIsUnsupported)
{
    Corner corner;
    BuildCorner(corner);
    ASSERT_NE(corner.Shared, nullptr);

    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();
    BpxTpStorage& storage = graph->Storage();

    BpxTpWire& wire = MakePolylineWire(storage, {
        BpxPoint3d(0.0, 0.0, 0.0),
        BpxPoint3d(0.0, -10.0, 0.0),
        BpxPoint3d(0.0, -10.0, -10.0),
        BpxPoint3d(0.0, 0.0, -10.0)}, true);

    BpxHandle<BpxCylinderSurface> cylinder = BpxMakeHandle<BpxCylinderSurface>(
        BpxPoint3d(0.0, -5.0, -5.0),
        BpxVector3d(0.0, 1.0, 0.0),
        5.0);

    BpxTpFace& curvedFace = storage.CreateFace(
        cylinder, wire, BpxOrientation::Forward);

    BpxResult<BpxShape> result = BpxChamferAlgo::ChamferEdge(
        *corner.First, curvedFace, *corner.Shared, 1.0, kLinearTolerance);

    EXPECT_FALSE(result.IsOk());
    EXPECT_EQ(result.Status(), BpxStatus::Unsupported);
}
