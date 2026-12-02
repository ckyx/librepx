/**
 * @file test_BpxMeshRobust.cpp
 * @brief 面网格验收门禁、曲率回退分辨率与候选评分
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

#include "BpxMesh.h"
#include "BpxMesh.h"
#include "BpxMeshRobust.h"
#include "BpxMesh.h"
#include "BpxMesh.h"
#include "BpxPlaneSurface.h"
#include "BpxSphereSurface.h"

#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

namespace
{
BpxMesh MakeQuad()
{
    BpxMesh mesh;
    mesh.Nodes() = {BpxMeshNode(BpxPoint3d(0.0, 0.0, 0.0)),
                    BpxMeshNode(BpxPoint3d(1.0, 0.0, 0.0)),
                    BpxMeshNode(BpxPoint3d(1.0, 1.0, 0.0)),
                    BpxMeshNode(BpxPoint3d(0.0, 1.0, 0.0))};
    mesh.Triangles().push_back(BpxMeshTriangle{0, 1, 2});
    mesh.Triangles().push_back(BpxMeshTriangle{0, 2, 3});
    return mesh;
}

std::vector<std::vector<BpxPoint3d>> QuadRing()
{
    return {{BpxPoint3d(0.0, 0.0, 0.0), BpxPoint3d(1.0, 0.0, 0.0),
             BpxPoint3d(1.0, 1.0, 0.0), BpxPoint3d(0.0, 1.0, 0.0)}};
}
}  // namespace

TEST(MeshRobustAcceptance, ValidQuadPasses)
{
    const BpxMesh mesh = MakeQuad();
    const auto report = BpxNsMesh::EvaluateFaceMeshAcceptance(
        mesh, {}, nullptr, QuadRing(), 0.1);

    EXPECT_TRUE(report.IsValid);
    EXPECT_EQ(report.TriangleCount, 2u);
    EXPECT_EQ(report.InvalidIndices, 0u);
    EXPECT_EQ(report.DegenerateTriangles, 0u);
    EXPECT_EQ(report.DuplicateTriangles, 0u);
    EXPECT_EQ(report.DirectedDuplicates, 0u);
    EXPECT_EQ(report.NonManifoldEdges, 0u);
    EXPECT_EQ(report.UnreferencedRingNodes, 0u);
    EXPECT_NEAR(report.MinAngleDeg, 45.0, 1e-9);
}

TEST(MeshRobustAcceptance, DetectsDuplicateAndNonManifold)
{
    BpxMesh mesh = MakeQuad();
    mesh.Triangles().push_back(BpxMeshTriangle{0, 1, 2});

    auto report = BpxNsMesh::EvaluateFaceMeshAcceptance(
        mesh, {}, nullptr, QuadRing(), 0.1);
    EXPECT_FALSE(report.IsValid);
    EXPECT_EQ(report.DuplicateTriangles, 1u);
    EXPECT_EQ(report.DirectedDuplicates, 3u);

    mesh.Triangles().push_back(BpxMeshTriangle{0, 3, 2});
    report = BpxNsMesh::EvaluateFaceMeshAcceptance(
        mesh, {}, nullptr, QuadRing(), 0.1);
    EXPECT_GT(report.NonManifoldEdges, 0u);
    EXPECT_TRUE(std::isinf(BpxNsMesh::ScoreMeshAcceptance(report, 0.1)));
}

TEST(MeshRobustAcceptance, DetectsBrokenRingSegments)
{
    const BpxMesh mesh = MakeQuad();
    const std::vector<std::vector<BpxPoint3d>> brokenRing = {
        {BpxPoint3d(0.0, 0.0, 0.0), BpxPoint3d(1.0, 1.0, 0.0),
         BpxPoint3d(1.0, 0.0, 0.0), BpxPoint3d(0.0, 1.0, 0.0)}};

    const auto report = BpxNsMesh::EvaluateFaceMeshAcceptance(
        mesh, {}, nullptr, brokenRing, 0.1);

    EXPECT_EQ(report.MissingRingEdges, 1u);
    EXPECT_FALSE(report.IsValid);
}

TEST(MeshRobustAcceptance, DetectsInvalidIndexAndUnusedRingNode)
{
    BpxMesh mesh = MakeQuad();
    mesh.Triangles()[0].C = 9;
    mesh.Nodes().push_back(BpxMeshNode(BpxPoint3d(0.0, 0.0, 1.0)));

    const std::vector<std::vector<BpxPoint3d>> ring = {
        {BpxPoint3d(0.0, 0.0, 0.0), BpxPoint3d(1.0, 0.0, 0.0),
         BpxPoint3d(1.0, 1.0, 0.0), BpxPoint3d(0.0, 1.0, 0.0),
         BpxPoint3d(0.0, 0.0, 1.0)}};
    const auto report = BpxNsMesh::EvaluateFaceMeshAcceptance(
        mesh, {}, nullptr, ring, 0.1);

    EXPECT_FALSE(report.IsValid);
    EXPECT_EQ(report.InvalidIndices, 1u);
    EXPECT_GT(report.UnreferencedRingNodes, 0u);
    EXPECT_TRUE(std::isinf(
        BpxNsMesh::ScoreMeshAcceptance(report, 0.1)));
}

TEST(MeshRobustAcceptance, DetectsDegenerateTriangle)
{
    BpxMesh mesh = MakeQuad();
    mesh.Triangles().push_back(BpxMeshTriangle{0, 0, 1});

    const auto report = BpxNsMesh::EvaluateFaceMeshAcceptance(
        mesh, {}, nullptr, QuadRing(), 0.1);

    EXPECT_EQ(report.DegenerateTriangles, 1u);
    EXPECT_FALSE(report.IsValid);
    EXPECT_TRUE(std::isinf(
        BpxNsMesh::ScoreMeshAcceptance(report, 0.1)));
}

TEST(MeshRobustResolution, PlaneUsesMinimumCellsAtAnyScale)
{
    const BpxPlaneSurface small(BpxPoint3d(0.0, 0.0, 0.0),
                                BpxVector3d(1.0, 0.0, 0.0),
                                BpxVector3d(0.0, 1.0, 0.0));
    const BpxPlaneSurface large(BpxPoint3d(0.0, 0.0, 0.0),
                                BpxVector3d(10.0, 0.0, 0.0),
                                BpxVector3d(0.0, 10.0, 0.0));

    const int a = BpxNsMesh::CurvatureGridResolution(
        small, 0.0, 1.0, 0.0, 1.0, 0.1, 0.5, 8, 128, 0);
    const int b = BpxNsMesh::CurvatureGridResolution(
        large, 0.0, 1.0, 0.0, 1.0, 0.1, 0.5, 8, 128, 0);

    EXPECT_EQ(a, 8);
    EXPECT_EQ(b, 8);
}

TEST(MeshRobustResolution, CurvatureAndDeflectionDriveCellCount)
{
    const BpxSphereSurface sphere(BpxPoint3d(0.0, 0.0, 0.0), 10.0);

    const int coarse = BpxNsMesh::CurvatureGridResolution(
        sphere, 0.4, 1.2, 1.0, 2.0, 0.5, 0.5, 8, 128, 0);
    const int fine = BpxNsMesh::CurvatureGridResolution(
        sphere, 0.4, 1.2, 1.0, 2.0, 0.05, 0.5, 8, 128, 0);

    EXPECT_GE(fine, coarse);
    EXPECT_GT(fine, 8);
    EXPECT_LE(fine, 128);

    const int budgeted = BpxNsMesh::CurvatureGridResolution(
        sphere, 0.4, 1.2, 1.0, 2.0, 0.05, 0.5, 8, 128, 200);
    EXPECT_LE(budgeted, 10);
}
