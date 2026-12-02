/**
 * @file  test_BpxIncrementalMeshFallback.cpp
 * @brief BpxIncrementalMesh：非平面/非圆柱面的参数 fallback 与 Status 测试
 *
 * 覆盖目标：
 *   1. NURBS 面（非平面/非圆柱）不再静默返回空，而是走 UntrimmedFallback；
 *   2. 球面同样走 fallback；圆柱面仍走原有裁剪路径并返回 Ok；
 *   3. 平面面保持 2 个三角形与 Ok；
 *   4. 平面偏差失败返回 PlaneDeviation，而不是 Ok。
 */
#include <gtest/gtest.h>

#include "TestShapes.h"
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
using namespace TestShapes;

#include "BpxCylinderSurface.h"
#include "BpxIncrementalMesh.h"
#include "BpxNurbsSurface.h"
#include "BpxPlaneSurface.h"
#include "BpxPoint3d.h"
#include "BpxShape.h"
#include "BpxTypedShape.h"
#include "BpxSphereSurface.h"
#include "BpxSurface3d.h"
#include "BpxTpWire.h"
#include "BpxVector3d.h"

#include <cmath>
#include <utility>
#include <vector>

namespace
{
constexpr double kPi = 3.141592653589793238462643383279502884;

BpxShape MakeRectangleWire(double z)
{
    return MakeWire(
        {BpxPoint3d(0.0, 0.0, z),
         BpxPoint3d(10.0, 0.0, z),
         BpxPoint3d(10.0, 10.0, z),
         BpxPoint3d(0.0, 10.0, z)},
        true);
}

BpxFace MakeSurfaceFace(BpxHandle<BpxSurface3d> surface, const BpxShape& wire)
{
    return BpxFace(MakeFace(std::move(surface), wire));
}

void ExpectFiniteNodes(const BpxFaceMesh& mesh)
{
    for (const BpxPoint3d& node : mesh.Nodes)
    {
        EXPECT_TRUE(std::isfinite(node.X()));
        EXPECT_TRUE(std::isfinite(node.Y()));
        EXPECT_TRUE(std::isfinite(node.Z()));
    }
}

}  // namespace

TEST(IncrementalMeshFallback, NurbsFaceProducesUntrimmedGeometry)
{
    const std::vector<std::vector<BpxPoint3d>> net = {
        {BpxPoint3d(0.0, 0.0, 0.0), BpxPoint3d(0.0, 10.0, 0.0)},
        {BpxPoint3d(10.0, 0.0, 0.0), BpxPoint3d(10.0, 10.0, 0.0)}};
    const std::vector<std::vector<double>> weights = {
        {1.0, 1.0}, {1.0, 1.0}};
    const std::vector<double> uKnots = {0.0, 0.0, 1.0, 1.0};
    const std::vector<double> vKnots = {0.0, 0.0, 1.0, 1.0};

    auto surface = BpxMakeHandle<BpxNurbsSurface>(
        net, weights, uKnots, vKnots, 1, 1);

    BpxShape wire = MakeRectangleWire(0.0);
    ASSERT_FALSE(wire.IsNull());

    const BpxTpWire& tpWire =
        *static_cast<const BpxTpWire*>(wire.Get());
    EXPECT_TRUE(tpWire.IsClosed());
    EXPECT_EQ(tpWire.CoEdgeCount(), 4u);

    BpxFace face = MakeSurfaceFace(surface, wire);

    ASSERT_TRUE(face);
    EXPECT_TRUE(face->OuterWire().IsClosed());

    BpxIncrementalMesh tessellator(0.1, 0.5);

    ASSERT_TRUE(tessellator.PerformFace(*face))
        << "status=" << static_cast<int>(tessellator.FaceMeshAt(0).Status);
    ASSERT_EQ(tessellator.FaceCount(), 1u);

    const BpxFaceMesh& mesh = tessellator.FaceMeshAt(0);

    EXPECT_GT(mesh.TriangleCount(), 0u);
    EXPECT_EQ(mesh.Status, BpxMeshStatus::UntrimmedFallback);
    ExpectFiniteNodes(mesh);
}

TEST(IncrementalMeshFallback, SphereFallsBackAndCylinderStaysTrimmed)
{
    auto sphere = BpxMakeHandle<BpxSphereSurface>(
        BpxPoint3d(0.0, 0.0, 0.0), 5.0);
    BpxShape sphereWire = MakeRectangleWire(0.0);
    const BpxTpWire& sphereTpWire =
        *static_cast<const BpxTpWire*>(sphereWire.Get());
    EXPECT_TRUE(sphereTpWire.IsClosed());

    BpxFace sphereFace = MakeSurfaceFace(sphere, sphereWire);

    ASSERT_TRUE(sphereFace);

    BpxIncrementalMesh sphereTessellator(0.1, 0.5);

    ASSERT_TRUE(sphereTessellator.PerformFace(*sphereFace))
        << "status="
        << static_cast<int>(sphereTessellator.FaceMeshAt(0).Status);

    const BpxFaceMesh& sphereMesh = sphereTessellator.FaceMeshAt(0);

    EXPECT_GT(sphereMesh.TriangleCount(), 0u);
    EXPECT_EQ(sphereMesh.Status, BpxMeshStatus::UntrimmedFallback);
    ExpectFiniteNodes(sphereMesh);

    auto cylinder = BpxMakeHandle<BpxCylinderSurface>(
        BpxPoint3d(0.0, 0.0, 0.0),
        BpxVector3d(0.0, 0.0, 1.0),
        2.0);

    // 圆柱边界取曲面上的参数矩形，走原有的 Project + 展开裁剪路径。
    BpxShape cylinderWire = MakeWire(
        {cylinder->Value(0.0, 0.0),
         cylinder->Value(kPi * 0.5, 0.0),
         cylinder->Value(kPi * 0.5, 1.0),
         cylinder->Value(0.0, 1.0)},
        true);

    ASSERT_FALSE(cylinderWire.IsNull());

    BpxFace cylinderFace = MakeSurfaceFace(cylinder, cylinderWire);

    ASSERT_TRUE(cylinderFace);

    BpxIncrementalMesh cylinderTessellator(0.1, 0.5);

    ASSERT_TRUE(cylinderTessellator.PerformFace(*cylinderFace));

    const BpxFaceMesh& cylinderMesh = cylinderTessellator.FaceMeshAt(0);

    EXPECT_GT(cylinderMesh.TriangleCount(), 0u);
    EXPECT_EQ(cylinderMesh.Status, BpxMeshStatus::Ok);
    ExpectFiniteNodes(cylinderMesh);
}

TEST(IncrementalMeshFallback, PlaneRegressionKeepsTwoTrianglesAndOkStatus)
{
    BpxFace face = BpxFace(MakePlanarFace(
        {BpxPoint3d(0.0, 0.0, 0.0),
         BpxPoint3d(10.0, 0.0, 0.0),
         BpxPoint3d(10.0, 10.0, 0.0),
         BpxPoint3d(0.0, 10.0, 0.0)}));

    ASSERT_TRUE(face);

    BpxIncrementalMesh tessellator(0.1, 0.5);

    ASSERT_TRUE(tessellator.PerformFace(*face));

    const BpxFaceMesh& mesh = tessellator.FaceMeshAt(0);

    EXPECT_EQ(mesh.TriangleCount(), 2u);
    EXPECT_EQ(mesh.Status, BpxMeshStatus::Ok);
}

TEST(IncrementalMeshFallback, PlaneDeviationReportsFailureStatus)
{
    auto plane = BpxMakeHandle<BpxPlaneSurface>(
        BpxPoint3d(0.0, 0.0, 0.0),
        BpxVector3d(1.0, 0.0, 0.0),
        BpxVector3d(0.0, 1.0, 0.0));

    // 线框整体偏离平面 10 mm，远超 0.1 mm 容差。
    BpxShape wire = MakeRectangleWire(10.0);
    ASSERT_FALSE(wire.IsNull());

    const BpxTpWire& tpWire =
        *static_cast<const BpxTpWire*>(wire.Get());
    EXPECT_TRUE(tpWire.IsClosed());

    BpxFace face = MakeSurfaceFace(plane, wire);

    ASSERT_TRUE(face);
    EXPECT_TRUE(face->OuterWire().IsClosed());

    BpxIncrementalMesh tessellator(0.1, 0.5);

    EXPECT_FALSE(tessellator.PerformFace(*face));
    ASSERT_EQ(tessellator.FaceCount(), 1u);

    EXPECT_EQ(tessellator.FaceMeshAt(0).Status,
              BpxMeshStatus::PlaneDeviation)
        << "status=" << static_cast<int>(tessellator.FaceMeshAt(0).Status);
}
