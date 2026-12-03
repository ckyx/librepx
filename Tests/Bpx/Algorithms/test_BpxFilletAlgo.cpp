#include <gtest/gtest.h>

#include "BpxCircle3d.h"
#include "BpxCylinderSurface.h"
#include "BpxFilletAlgo.h"
#include "BpxLine3d.h"
#include "BpxPlaneSurface.h"
#include "BpxTpCoEdge.h"
#include "BpxTpCompound.h"
#include "BpxTpEdge.h"
#include "BpxTpFace.h"
#include "BpxTpGraph.h"
#include "BpxTpStorage.h"
#include "BpxTpVertex.h"
#include "BpxVector3d.h"
#include "BpxTpWire.h"
#include "Support.h"

#include <cmath>
#include <cstddef>
#include <vector>

namespace
{

using namespace BpxNsFoundation;
using namespace BpxNsGeometry;
using namespace BpxNsTopology;
using namespace BpxNsShape;
using namespace BpxNsAlgorithms;

using TestSupport::Delta;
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

TEST(BpxFilletAlgo, QuarterRoundProducesCylinderBlend)
{
    Corner corner;
    BuildCorner(corner);
    ASSERT_NE(corner.Shared, nullptr);

    BpxResult<BpxShape> result = BpxFilletAlgo::FilletEdge(
        *corner.First, *corner.Second, *corner.Shared, 4.0, kLinearTolerance);

    ASSERT_TRUE(result.IsOk()) << BpxStatusMessage(result.Status());

    const BpxShape& shape = result.Value();
    ASSERT_EQ(shape.ShapeType(), BpxShapeType::Compound);

    const BpxTpCompound& compound =
        *static_cast<const BpxTpCompound*>(shape.Get());
    ASSERT_EQ(compound.ShapeCount(), 3u);

    const BpxTpFace& blend = FaceOf(shape, 2);
    const BpxCylinderSurface* cylinder =
        dynamic_cast<const BpxCylinderSurface*>(&blend.Surface());
    ASSERT_NE(cylinder, nullptr);

    EXPECT_DOUBLE_EQ(cylinder->Radius(), 4.0);

    // 轴线平行于原棱方向
    const BpxVector3d axis = cylinder->AxisDirection();
    EXPECT_NEAR(std::fabs(axis.Y()), 1.0, 1e-9);
    EXPECT_NEAR(axis.X(), 0.0, 1e-9);
    EXPECT_NEAR(axis.Z(), 0.0, 1e-9);

    // 圆心位于两条切线的角平分线内：( -4, 0, -4 )
    const BpxPoint3d origin = cylinder->Origin();
    EXPECT_NEAR(origin.X(), -4.0, 1e-9);
    EXPECT_NEAR(origin.Z(), -4.0, 1e-9);

    // 过渡面外环：两条切线 + 两端圆弧
    const BpxTpWire& wire = blend.OuterWire();
    EXPECT_EQ(wire.CoEdgeCount(), 4u);

    int circleCount = 0;

    for (std::size_t i = 0; i < wire.CoEdgeCount(); ++i)
    {
        const BpxTpEdge& edge = wire.GetCoEdge(i).GetEdge();

        if (dynamic_cast<const BpxCircle3d*>(&edge.Curve()) != nullptr)
        {
            ++circleCount;
        }
    }

    EXPECT_EQ(circleCount, 2);
}

TEST(BpxFilletAlgo, SmallRadiusKeepsCylinderBlend)
{
    Corner corner;
    BuildCorner(corner);
    ASSERT_NE(corner.Shared, nullptr);

    const double radius = 0.5;
    BpxResult<BpxShape> result = BpxFilletAlgo::FilletEdge(
        *corner.First, *corner.Second, *corner.Shared, radius, kLinearTolerance);

    ASSERT_TRUE(result.IsOk()) << BpxStatusMessage(result.Status());
    ASSERT_EQ(result.Value().ShapeType(), BpxShapeType::Compound);

    const BpxCylinderSurface* cylinder =
        dynamic_cast<const BpxCylinderSurface*>(&FaceOf(result.Value(), 2).Surface());
    ASSERT_NE(cylinder, nullptr);

    EXPECT_DOUBLE_EQ(cylinder->Radius(), radius);
    EXPECT_NEAR(cylinder->Origin().X(), -radius, 1e-9);
    EXPECT_NEAR(cylinder->Origin().Z(), -radius, 1e-9);
}

TEST(BpxFilletAlgo, RadiusBeyondFaceSizeIsUnsupported)
{
    Corner corner;
    BuildCorner(corner);
    ASSERT_NE(corner.Shared, nullptr);

    BpxResult<BpxShape> result = BpxFilletAlgo::FilletEdge(
        *corner.First, *corner.Second, *corner.Shared, 20.0, kLinearTolerance);

    EXPECT_FALSE(result.IsOk());
    EXPECT_EQ(result.Status(), BpxStatus::Unsupported);
}

TEST(BpxFilletAlgo, NonPositiveRadiusIsInvalidInput)
{
    Corner corner;
    BuildCorner(corner);
    ASSERT_NE(corner.Shared, nullptr);

    BpxResult<BpxShape> result = BpxFilletAlgo::FilletEdge(
        *corner.First, *corner.Second, *corner.Shared, 0.0, kLinearTolerance);

    EXPECT_FALSE(result.IsOk());
    EXPECT_EQ(result.Status(), BpxStatus::InvalidInput);
}

TEST(BpxFilletAlgo, CurvedEdgeIsUnsupported)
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

    BpxResult<BpxShape> result = BpxFilletAlgo::FilletEdge(
        *corner.First, *corner.Second, curved, 1.0, kLinearTolerance);

    EXPECT_FALSE(result.IsOk());
    EXPECT_EQ(result.Status(), BpxStatus::Unsupported);
}

TEST(BpxFilletAlgo, CurvedFaceIsUnsupported)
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

    BpxResult<BpxShape> result = BpxFilletAlgo::FilletEdge(
        *corner.First, curvedFace, *corner.Shared, 1.0, kLinearTolerance);

    EXPECT_FALSE(result.IsOk());
    EXPECT_EQ(result.Status(), BpxStatus::Unsupported);
}