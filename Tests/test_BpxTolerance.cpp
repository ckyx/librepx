#include <gtest/gtest.h>

#include "BpxNs.h"

// 全库类型都在 BpxNs<模块名> 命名空间里，用例里直接用短名
using namespace BpxNsFoundation;
using namespace BpxNsMath;
using namespace BpxNsGeometry;
using namespace BpxNsShape;
using namespace BpxNsTopology;
using namespace BpxNsMesh;
using namespace BpxNsModeling;
using namespace BpxNsAlgorithms;
using namespace BpxNsIo;
using namespace BpxNsVisual;

#include "BpxTolerance.h"

#include <limits>

TEST(BpxTolerance, DefaultsArePositive)
{
    const BpxTolerance tolerance = BpxDefaultTolerance();

    EXPECT_TRUE(tolerance.IsValid());
    EXPECT_GT(tolerance.linear, 0.0);
    EXPECT_GT(tolerance.angular, 0.0);
}

TEST(BpxTolerance, NearlyEqualWithinTolerance)
{
    EXPECT_TRUE(BpxNearlyEqual(1.0, 1.0 + 1e-7));
    EXPECT_TRUE(BpxNearlyEqual(1.0, 1.0));
    EXPECT_FALSE(BpxNearlyEqual(1.0, 1.0 + 1e-3));
}

TEST(BpxTolerance, NearlyZeroAndComparisons)
{
    EXPECT_TRUE(BpxNearlyZero(1e-9));
    EXPECT_FALSE(BpxNearlyZero(1e-3));

    EXPECT_TRUE(BpxNearlyLess(1.0, 2.0));
    EXPECT_FALSE(BpxNearlyLess(1.0, 1.0 + 1e-9));
    EXPECT_TRUE(BpxNearlyGreater(2.0, 1.0));
    EXPECT_FALSE(BpxNearlyGreater(1.0 + 1e-9, 1.0));
}

TEST(BpxTolerance, NonFiniteHandling)
{
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();

    EXPECT_FALSE(BpxNearlyEqual(nan, nan));
    EXPECT_FALSE(BpxNearlyZero(nan));
    EXPECT_TRUE(BpxNearlyEqual(inf, inf));
    EXPECT_FALSE(BpxNearlyEqual(inf, -inf));
    EXPECT_FALSE(BpxNearlyEqual(inf, 1.0));
}

TEST(BpxTolerance, InvalidToleranceRejected)
{
    BpxTolerance zero;
    zero.linear = 0.0;
    EXPECT_FALSE(zero.IsValid());

    BpxTolerance negative;
    negative.angular = -1.0;
    EXPECT_FALSE(negative.IsValid());
}

#include "BpxLine3d.h"
#include "BpxTpEdge.h"
#include "BpxTpVertex.h"
#include "BpxVector3d.h"

TEST(BpxTolerance, EntitiesCarryTolerance)
{
    BpxTpVertex vertex(1, BpxPoint3d(0.0, 0.0, 0.0));
    EXPECT_DOUBLE_EQ(vertex.Tolerance().linear, BpxDefaultLinearTolerance);
    EXPECT_DOUBLE_EQ(vertex.Tolerance().angular, BpxDefaultAngularTolerance);

    const BpxPoint3d start(0.0, 0.0, 0.0);
    const BpxPoint3d end(10.0, 0.0, 0.0);
    BpxLine3d line(start, BpxVector3d(10.0, 0.0, 0.0));
    BpxTpVertex startVertex(2, start);
    BpxTpVertex endVertex(3, end);

    BpxTpEdge edge(4, line, startVertex, endVertex,
                   0.0, 1.0, BpxOrientation::Forward, 1e-5);

    EXPECT_DOUBLE_EQ(edge.Tolerance().linear, 1e-5);
    EXPECT_DOUBLE_EQ(edge.LinearTolerance(), 1e-5);
}

#include "BpxLine3d.h"
#include "BpxTpGraph.h"

TEST(BpxTolerance, StoragePropagatesTolerance)
{
    BpxTpGraph graph(BpxTolerance{1e-3, 1e-6});

    BpxTpVertex& start = graph.Storage().CreateVertex(BpxPoint3d(0.0, 0.0, 0.0));
    BpxTpVertex& end = graph.Storage().CreateVertex(BpxPoint3d(10.0, 0.0, 0.0));

    EXPECT_DOUBLE_EQ(start.Tolerance().linear, 1e-3);
    EXPECT_DOUBLE_EQ(start.Tolerance().angular, 1e-6);

    BpxTpEdge& edge = graph.Storage().CreateEdge(
        BpxMakeHandle<BpxLine3d>(
            BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(10.0, 0.0, 0.0)),
        start, end, 0.0, 1.0, BpxOrientation::Forward, 0.0);

    EXPECT_DOUBLE_EQ(edge.Tolerance().linear, 1e-3);
}
