#include <gtest/gtest.h>

#include "BpxNs.h"
#include "BpxMakeCompound.h"
#include "BpxTypedShape.h"
#include "TestShapes.h"

using namespace BpxNsFoundation;
using namespace BpxNsMath;
using namespace BpxNsGeometry;
using namespace BpxNsShape;
using namespace BpxNsTopology;
using namespace BpxNsModeling;
using namespace TestShapes;

#include <stdexcept>
#include <vector>

//==============================================================================
// BpxMakeCompound：形状列表 → Compound
//==============================================================================

TEST(MakeCompound, VertexEdgeWireAcrossGraphs)
{
    // 三个子形状各自来自不同的图，复合体要能把它们拼到一起
    BpxShape v0 = MakeVertex(BpxPoint3d(0.0, 0.0, 0.0));
    BpxShape v1 = MakeVertex(BpxPoint3d(10.0, 0.0, 0.0));

    BpxShape edge = MakeEdge(
        v0, v1,
        BpxLine3d(BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(10.0, 0.0, 0.0)),
        0.0, 1.0);

    BpxShape wire = MakeWire({edge}, false);

    BpxMakeCompound maker({v0, edge, wire});
    BpxShape shape = maker.Shape();

    ASSERT_EQ(shape.ShapeType(), BpxShapeType::Compound);

    BpxResult<BpxCompound> result = maker.Make();
    ASSERT_TRUE(result.IsOk());

    const BpxCompound& compound = result.Value();
    EXPECT_EQ(compound->ShapeCount(), 3u);
    EXPECT_EQ(compound->GetShape(0).ShapeType(), BpxShapeType::Vertex);
    EXPECT_EQ(compound->GetShape(1).ShapeType(), BpxShapeType::Edge);
    EXPECT_EQ(compound->GetShape(2).ShapeType(), BpxShapeType::Wire);
}

TEST(MakeCompound, EmptyListReturnsEmptyShape)
{
    BpxMakeCompound maker(std::vector<BpxShape>{});

    EXPECT_TRUE(maker.Shape().IsNull());
    EXPECT_FALSE(maker.Make().IsOk());
}

TEST(MakeCompound, NullChildThrows)
{
    BpxShape vertex = MakeVertex(BpxPoint3d(0.0, 0.0, 0.0));

    EXPECT_THROW(
        BpxMakeCompound({vertex, BpxShape()}),
        std::invalid_argument);
}

TEST(MakeCompound, ResultOutlivesMaker)
{
    BpxShape vertex = MakeVertex(BpxPoint3d(1.0, 2.0, 3.0));

    BpxResult<BpxCompound> result = [&] {
        BpxMakeCompound maker({vertex});
        return maker.Make();
    }();

    ASSERT_TRUE(result.IsOk());
    EXPECT_EQ(result.Value()->ShapeCount(), 1u);
}
