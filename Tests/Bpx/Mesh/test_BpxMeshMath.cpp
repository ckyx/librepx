/**
 * @file test_BpxMeshMath.cpp
 * @brief Mesh 统一数学与拓扑键工具类
 */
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

#include "BpxMeshDomain.h"

#include <cmath>

TEST(BpxMeshMath, EdgeKeysAreStableAndDirectionAware)
{
    const BpxNsMesh::BpxMeshTopoKeys keys;

    EXPECT_EQ(keys.UndirectedEdge(3, 7), keys.UndirectedEdge(7, 3));
    EXPECT_NE(keys.DirectedEdge(3, 7), keys.DirectedEdge(7, 3));
    EXPECT_EQ(keys.UndirectedEdge(3, 7), keys.DirectedEdge(3, 7));
}

TEST(BpxMeshMath, TriangleKeyIgnoresWinding)
{
    const BpxNsMesh::BpxMeshTopoKeys keys;

    EXPECT_EQ(keys.Triangle(1, 2, 3), keys.Triangle(3, 2, 1));
    EXPECT_EQ(keys.Triangle(1, 2, 3), keys.Triangle(2, 3, 1));
    EXPECT_NE(keys.Triangle(1, 2, 3), keys.Triangle(1, 2, 4));
}

TEST(BpxMeshMath, GeometryHelpersMatchExpectedValues)
{
    const BpxNsMesh::BpxMeshMath math;
    const BpxNsMesh::BpxMeshGeometry geometry;

    const BpxPoint3d origin(0.0, 0.0, 0.0);
    const BpxPoint3d xAxis(1.0, 0.0, 0.0);
    const BpxPoint3d yAxis(0.0, 1.0, 0.0);

    EXPECT_DOUBLE_EQ(math.Distance(origin, xAxis), 1.0);
    EXPECT_DOUBLE_EQ(math.Distance2(origin, yAxis), 1.0);
    EXPECT_DOUBLE_EQ(geometry.TurnAngle(yAxis, origin, xAxis),
                     std::acos(0.0));
    EXPECT_DOUBLE_EQ(geometry.Degrees(std::acos(-1.0)), 180.0);

    const BpxNsMeshDetail::Point2d a{0.0, 0.0, 0};
    const BpxNsMeshDetail::Point2d b{2.0, 0.0, 0};
    const BpxNsMeshDetail::Point2d c{0.0, 2.0, 0};
    EXPECT_DOUBLE_EQ(geometry.SignedArea2D(a, b, c), 2.0);
}
