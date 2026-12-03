#include <gtest/gtest.h>

#include "BpxLine3d.h"
#include "BpxMakePrimary.h"
#include "BpxPlaneSurface.h"
#include "BpxTpCompound.h"
#include "BpxTpEdge.h"
#include "BpxTpFace.h"
#include "BpxTpWire.h"

#include <cmath>
#include <stdexcept>
#include "BpxNs.h"

namespace
{

using namespace BpxNsFoundation;
using namespace BpxNsGeometry;
using namespace BpxNsShape;
using namespace BpxNsTopology;
using namespace BpxNsModeling;

const BpxPoint3d k0(0.0, 0.0, 0.0);
const BpxPoint3d k1(-10.0, 0.0, 0.0);
const BpxPoint3d k2(-10.0, -10.0, 0.0);
const BpxPoint3d k3(0.0, -10.0, 0.0);
const BpxPoint3d k4(0.0, -10.0, -10.0);
const BpxPoint3d k5(0.0, 0.0, -10.0);

bool WireHasEdge(const BpxShape& wire, const BpxShape& edge)
{
    const BpxTpWire& tpWire = static_cast<const BpxTpWire&>(*wire.Get());

    for (std::size_t i = 0; i < tpWire.CoEdgeCount(); ++i)
    {
        if (tpWire.GetCoEdge(i).GetEdge().IsSame(*edge.Get()))
        {
            return true;
        }
    }

    return false;
}

}  // namespace

TEST(BpxMakePrimary, VertexReusesSameCoordinate)
{
    BpxMakePrimary first(k0);
    BpxMakePrimary second(first.Graph(), BpxPoint3d(1e-9, 0.0, 0.0));

    BpxResult<BpxVertex> a = first.MakeAs<BpxVertex>();
    BpxResult<BpxVertex> b = second.MakeAs<BpxVertex>();

    ASSERT_TRUE(a.IsOk());
    ASSERT_TRUE(b.IsOk());
    EXPECT_EQ(a.Value().Shape().Get(), b.Value().Shape().Get());
}

TEST(BpxMakePrimary, SegmentBuildsEdge)
{
    BpxMakePrimary maker(k0, k1);

    BpxResult<BpxEdge> edge = maker.MakeAs<BpxEdge>();

    ASSERT_TRUE(edge.IsOk());
    EXPECT_EQ(edge.Value().Shape().ShapeType(), BpxShapeType::Edge);
    EXPECT_NE(dynamic_cast<const BpxLine3d*>(&edge.Value()->Curve()), nullptr);
}

TEST(BpxMakePrimary, WrongTypeIsInvalidTopology)
{
    BpxMakePrimary maker(k0, k1);

    BpxResult<BpxVertex> vertex = maker.MakeAs<BpxVertex>();

    EXPECT_FALSE(vertex.IsOk());
    EXPECT_EQ(vertex.Status(), BpxStatus::InvalidTopology);
}

TEST(BpxMakePrimary, ClosedWireHasOneCoEdgePerPoint)
{
    BpxMakePrimary maker({k0, k1, k2, k3});

    BpxResult<BpxWire> wire = maker.MakeAs<BpxWire>();

    ASSERT_TRUE(wire.IsOk());
    EXPECT_EQ(wire.Value()->CoEdgeCount(), 4u);
}

TEST(BpxMakePrimary, OpenWireKeepsItsPoints)
{
    BpxMakePrimary maker({k0, k1, k2}, false);

    BpxResult<BpxWire> wire = maker.MakeAs<BpxWire>();

    ASSERT_TRUE(wire.IsOk());
    EXPECT_EQ(wire.Value()->CoEdgeCount(), 2u);
}

TEST(BpxMakePrimary, TwoWiresShareTheSameEdge)
{
    BpxMakePrimary wireMakerA({k0, k1, k2, k3});
    BpxMakePrimary wireMakerB(wireMakerA.Graph(), {k0, k3, k4, k5});

    BpxResult<BpxWire> wireA = wireMakerA.MakeAs<BpxWire>();
    BpxResult<BpxWire> wireB = wireMakerB.MakeAs<BpxWire>();
    ASSERT_TRUE(wireA.IsOk());
    ASSERT_TRUE(wireB.IsOk());

    BpxMakePrimary edgeMaker(wireMakerA.Graph(), k0, k3);
    BpxResult<BpxEdge> shared = edgeMaker.MakeAs<BpxEdge>();
    ASSERT_TRUE(shared.IsOk());

    EXPECT_TRUE(WireHasEdge(wireA.Value().Shape(), shared.Value().Shape()));
    EXPECT_TRUE(WireHasEdge(wireB.Value().Shape(), shared.Value().Shape()));
}

TEST(BpxMakePrimary, PlaneFaceFromWire)
{
    BpxMakePrimary wireMaker({k0, k1, k2, k3});
    BpxResult<BpxWire> wire = wireMaker.MakeAs<BpxWire>();
    ASSERT_TRUE(wire.IsOk());

    BpxMakePrimary faceMaker(
        wire.Value().Shape(), k0,
        BpxVector3d(-1.0, 0.0, 0.0), BpxVector3d(0.0, -1.0, 0.0));

    BpxResult<BpxFace> face = faceMaker.MakeAs<BpxFace>();

    ASSERT_TRUE(face.IsOk());
    const BpxPlaneSurface* plane =
        dynamic_cast<const BpxPlaneSurface*>(&face.Value()->Surface());
    ASSERT_NE(plane, nullptr);
    EXPECT_NEAR(plane->NormalDirection().Z(), 1.0, 1e-9);
}

TEST(BpxMakePrimary, FaceFitsPlaneFromWire)
{
    BpxMakePrimary wireMaker({k0, k1, k2, k3});
    BpxResult<BpxWire> wire = wireMaker.MakeAs<BpxWire>();
    ASSERT_TRUE(wire.IsOk());

    BpxMakePrimary faceMaker(wire.Value().Shape());
    BpxResult<BpxFace> face = faceMaker.MakeAs<BpxFace>();

    ASSERT_TRUE(face.IsOk());
    const BpxPlaneSurface* plane =
        dynamic_cast<const BpxPlaneSurface*>(&face.Value()->Surface());
    ASSERT_NE(plane, nullptr);
    EXPECT_NEAR(std::fabs(plane->NormalDirection().Z()), 1.0, 1e-9);
}

TEST(BpxMakePrimary, CompoundCollectsFaces)
{
    BpxMakePrimary wireMakerA({k0, k1, k2, k3});
    BpxMakePrimary wireMakerB(wireMakerA.Graph(), {k0, k3, k4, k5});

    BpxResult<BpxWire> wireA = wireMakerA.MakeAs<BpxWire>();
    BpxResult<BpxWire> wireB = wireMakerB.MakeAs<BpxWire>();
    ASSERT_TRUE(wireA.IsOk());
    ASSERT_TRUE(wireB.IsOk());

    BpxMakePrimary faceMakerA(
        wireA.Value().Shape(), k0,
        BpxVector3d(-1.0, 0.0, 0.0), BpxVector3d(0.0, -1.0, 0.0));
    BpxMakePrimary faceMakerB(
        wireB.Value().Shape(), k0,
        BpxVector3d(0.0, -1.0, 0.0), BpxVector3d(0.0, 0.0, -1.0));

    BpxResult<BpxFace> faceA = faceMakerA.MakeAs<BpxFace>();
    BpxResult<BpxFace> faceB = faceMakerB.MakeAs<BpxFace>();
    ASSERT_TRUE(faceA.IsOk());
    ASSERT_TRUE(faceB.IsOk());

    BpxMakePrimary compoundMaker({faceA.Value().Shape(), faceB.Value().Shape()});
    BpxResult<BpxCompound> compound = compoundMaker.MakeAs<BpxCompound>();

    ASSERT_TRUE(compound.IsOk());
    EXPECT_EQ(compound.Value()->ShapeCount(), 2u);
}

TEST(BpxMakePrimary, CurveBuildsEdge)
{
    BpxHandle<BpxLine3d> curve =
        BpxMakeHandle<BpxLine3d>(k0, BpxVector3d(1.0, 0.0, 0.0));

    BpxMakePrimary maker(curve, 0.0, 10.0);
    BpxResult<BpxEdge> edge = maker.MakeAs<BpxEdge>();

    ASSERT_TRUE(edge.IsOk());
    EXPECT_NEAR(edge.Value()->StartVertex().Point().X(), 0.0, 1e-9);
    EXPECT_NEAR(edge.Value()->EndVertex().Point().X(), 10.0, 1e-9);
}

TEST(BpxMakePrimary, RepeatedMakeReturnsSameShape)
{
    BpxMakePrimary maker({k0, k1, k2, k3});

    BpxResult<BpxWire> first = maker.MakeAs<BpxWire>();
    BpxResult<BpxWire> second = maker.MakeAs<BpxWire>();

    ASSERT_TRUE(first.IsOk());
    ASSERT_TRUE(second.IsOk());
    EXPECT_EQ(first.Value().Shape().Get(), second.Value().Shape().Get());
}

TEST(BpxMakePrimary, SinglePointIsVertexNotWire)
{
    BpxMakePrimary maker({k0});

    EXPECT_EQ(maker.InputKind(), BpxMakePrimary::Input::Point);
    EXPECT_TRUE(maker.MakeAs<BpxVertex>().IsOk());
    EXPECT_EQ(maker.MakeAs<BpxWire>().Status(), BpxStatus::InvalidTopology);
}

TEST(BpxMakePrimary, RejectsTooFewPoints)
{
    BpxMakePrimary maker(std::vector<BpxPoint3d>{k0});

    EXPECT_EQ(maker.InputKind(), BpxMakePrimary::Input::Polyline);
    EXPECT_EQ(maker.MakeAs<BpxWire>().Status(), BpxStatus::InvalidInput);
}

TEST(BpxMakePrimary, RejectsCoincidentNeighbours)
{
    BpxMakePrimary maker({k0, k0, k2});

    EXPECT_EQ(maker.MakeAs<BpxWire>().Status(), BpxStatus::InvalidInput);
}

TEST(BpxMakePrimary, RejectsShapeFromAnotherGraph)
{
    BpxMakePrimary first({k0, k1, k2, k3});
    BpxResult<BpxWire> wire = first.MakeAs<BpxWire>();
    ASSERT_TRUE(wire.IsOk());

    BpxMakePrimary second({k0, k1, k2, k3});
    BpxResult<BpxWire> otherWire = second.MakeAs<BpxWire>();
    ASSERT_TRUE(otherWire.IsOk());

    BpxMakePrimary compoundMaker(
        {wire.Value().Shape(), otherWire.Value().Shape()});

    EXPECT_EQ(
        compoundMaker.MakeAs<BpxCompound>().Status(),
        BpxStatus::InvalidTopology);
}

TEST(BpxMakePrimary, SeparateGraphsShareNoEdge)
{
    // 不传图：第二条线框自建一张图，p0/p3 与那条棱都是各自独立的实体
    BpxMakePrimary wireMakerA({k0, k1, k2, k3});
    BpxMakePrimary wireMakerB({k0, k3, k4, k5});

    BpxResult<BpxWire> wireA = wireMakerA.MakeAs<BpxWire>();
    BpxResult<BpxWire> wireB = wireMakerB.MakeAs<BpxWire>();
    ASSERT_TRUE(wireA.IsOk());
    ASSERT_TRUE(wireB.IsOk());

    EXPECT_NE(wireMakerA.Graph().Get(), wireMakerB.Graph().Get());

    BpxMakePrimary edgeMaker(wireMakerA.Graph(), k0, k3);
    BpxResult<BpxEdge> sharedA = edgeMaker.MakeAs<BpxEdge>();
    ASSERT_TRUE(sharedA.IsOk());

    EXPECT_TRUE(WireHasEdge(wireA.Value().Shape(), sharedA.Value().Shape()));
    EXPECT_FALSE(WireHasEdge(wireB.Value().Shape(), sharedA.Value().Shape()));

    // 两张面分属两张图，装不进同一个 Compound，圆角/倒角因此拿不到共享棱
    BpxMakePrimary faceMakerA(
        wireA.Value().Shape(), k0,
        BpxVector3d(-1.0, 0.0, 0.0), BpxVector3d(0.0, -1.0, 0.0));
    BpxMakePrimary faceMakerB(
        wireB.Value().Shape(), k0,
        BpxVector3d(0.0, -1.0, 0.0), BpxVector3d(0.0, 0.0, -1.0));

    BpxResult<BpxFace> faceA = faceMakerA.MakeAs<BpxFace>();
    BpxResult<BpxFace> faceB = faceMakerB.MakeAs<BpxFace>();
    ASSERT_TRUE(faceA.IsOk());
    ASSERT_TRUE(faceB.IsOk());

    BpxMakePrimary compoundMaker({faceA.Value().Shape(), faceB.Value().Shape()});

    EXPECT_EQ(
        compoundMaker.MakeAs<BpxCompound>().Status(),
        BpxStatus::InvalidTopology);
}

TEST(BpxMakePrimary, EmptyInputIsEmptyShape)
{
    BpxMakePrimary maker;

    EXPECT_EQ(maker.MakeAs<BpxVertex>().Status(), BpxStatus::EmptyShape);
}
