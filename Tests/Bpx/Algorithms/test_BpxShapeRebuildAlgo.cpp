/**
 * @file  test_BpxShapeRebuildAlgo.cpp
 * @brief  形状重建：几何保真、顶点/边池化、复合体递归
 * @ingroup Tests
 */
#include "Support.h"
#include "BpxNs.h"

#include <gtest/gtest.h>

using namespace BpxNsFoundation;
using namespace BpxNsMath;
using namespace BpxNsGeometry;
using namespace BpxNsShape;
using namespace BpxNsTopology;
using namespace BpxNsModeling;
using namespace BpxNsAlgorithms;
using namespace TestSupport;

#include "BpxShapeRebuildAlgo.h"
#include "BpxPlaneSurface.h"
#include "BpxTpCoEdge.h"
#include "BpxTpCompound.h"
#include "BpxTpEdge.h"
#include "BpxTpFace.h"
#include "BpxTpGraph.h"
#include "BpxTpStorage.h"
#include "BpxTpWire.h"

TEST(BpxShapeRebuildAlgo, FaceWithHoleIsRebuiltIntoNewGraph)
{
    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();
    BpxTpStorage& storage = graph->Storage();

    BpxTpFace& face = TestSupport::MakePlanarFace(
        storage,
        {BpxPoint3d(0.0, 0.0, 0.0),
         BpxPoint3d(20.0, 0.0, 0.0),
         BpxPoint3d(20.0, 20.0, 0.0),
         BpxPoint3d(0.0, 20.0, 0.0)},
        {{BpxPoint3d(5.0, 5.0, 0.0),
          BpxPoint3d(15.0, 5.0, 0.0),
          BpxPoint3d(15.0, 15.0, 0.0),
          BpxPoint3d(5.0, 15.0, 0.0)}});

    BpxResult<BpxShape> rebuilt = BpxShapeRebuildAlgo::Rebuild(face, 1e-9);

    ASSERT_TRUE(rebuilt.IsOk()) << BpxStatusMessage(rebuilt.Status());
    EXPECT_EQ(rebuilt.Value().ShapeType(), BpxShapeType::Face);

    const BpxTpFace& copy = *static_cast<const BpxTpFace*>(rebuilt.Value().Get());

    EXPECT_EQ(copy.OuterWire().CoEdgeCount(), 4u);
    EXPECT_TRUE(copy.OuterWire().IsClosed());
    ASSERT_EQ(copy.InnerWireCount(), 1u);
    EXPECT_TRUE(copy.GetInnerWire(0).IsClosed());
    EXPECT_NE(dynamic_cast<const BpxPlaneSurface*>(&copy.Surface()), nullptr);

    // 重建后的图与原图互不依赖
    EXPECT_NE(rebuilt.Value().Rep(), graph.Get());
}

TEST(BpxShapeRebuildAlgo, SharedEdgeIsReusedInsideOneRebuild)
{
    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();
    BpxTpStorage& storage = graph->Storage();

    BpxTpFace& first = TestSupport::MakePlanarFace(
        storage,
        {BpxPoint3d(0.0, 0.0, 0.0),
         BpxPoint3d(10.0, 0.0, 0.0),
         BpxPoint3d(10.0, 10.0, 0.0),
         BpxPoint3d(0.0, 10.0, 0.0)},
        {});

    BpxTpFace& second = TestSupport::MakePlanarFace(
        storage,
        {BpxPoint3d(10.0, 0.0, 0.0),
         BpxPoint3d(20.0, 0.0, 0.0),
         BpxPoint3d(20.0, 10.0, 0.0),
         BpxPoint3d(10.0, 10.0, 0.0)},
        {});

    BpxTpCompound& compound = storage.CreateCompound();
    storage.AddShape(compound, first);
    storage.AddShape(compound, second);

    BpxResult<BpxShape> rebuilt = BpxShapeRebuildAlgo::Rebuild(compound, 1e-9);

    ASSERT_TRUE(rebuilt.IsOk()) << BpxStatusMessage(rebuilt.Status());
    ASSERT_EQ(rebuilt.Value().ShapeType(), BpxShapeType::Compound);

    const BpxTpCompound& copy =
        *static_cast<const BpxTpCompound*>(rebuilt.Value().Get());
    ASSERT_EQ(copy.ShapeCount(), 2u);

    const BpxTpFace& copyFirst = static_cast<const BpxTpFace&>(copy.GetShape(0));
    const BpxTpFace& copySecond = static_cast<const BpxTpFace&>(copy.GetShape(1));

    EXPECT_EQ(copyFirst.OuterWire().CoEdgeCount(), 4u);
    EXPECT_EQ(copySecond.OuterWire().CoEdgeCount(), 4u);

    // 公共边（x = 10，从 (10,0) 到 (10,10) 与反向）应复用同一条 BpxTpEdge
    bool shared = false;

    for (std::size_t i = 0; i < copyFirst.OuterWire().CoEdgeCount(); ++i)
    {
        const BpxTpEdge& edge = copyFirst.OuterWire().GetCoEdge(i).GetEdge();

        for (std::size_t k = 0; k < copySecond.OuterWire().CoEdgeCount(); ++k)
        {
            if (&edge == &copySecond.OuterWire().GetCoEdge(k).GetEdge())
            {
                shared = true;
            }
        }
    }

    EXPECT_TRUE(shared);
}
