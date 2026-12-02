/**
 * @file  test_BpxNodeTable.cpp
 * @brief 全局节点表与焊接合并用例（MT-Node）
 *
 * 覆盖目标：
 *   1. 节点表：同位置点复用全局下标；snap 内合并、snap 外分开；
 *   2. 焊接合并：两张面共享边上的重复节点只保留一份，三角形复用全局下标；
 *   3. 焊接合并仍继承输入的降级状态。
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
#include "BpxIncrementalMesh.h"
#include "BpxMesh.h"
#include "BpxMesh.h"
#include "BpxMesh.h"
#include "BpxMesh.h"
#include "BpxPoint3d.h"
#include "BpxVector3d.h"

namespace
{
BpxMesh MakeMesh(const std::vector<BpxPoint3d>& points,
                 const std::vector<BpxMeshTriangle>& triangles)
{
    BpxMesh mesh;
    mesh.AssignNodes(points);
    mesh.Triangles() = triangles;
    mesh.SetStatus(BpxMeshStatus::Ok);
    return mesh;
}
} // namespace

// NT-01 同位置点复用同一全局下标，不同位置分配不同下标
TEST(MeshNodeTable, CoincidentPointsShareIndex)
{
    BpxNsMesh::BpxNodeTable table;

    const BpxPoint3d a(0.0, 0.0, 0.0);
    const BpxPoint3d b(10.0, 0.0, 0.0);

    const std::uint32_t a1 = table.InsertOrFind(a);
    const std::uint32_t a2 = table.InsertOrFind(a);
    const std::uint32_t b1 = table.InsertOrFind(b);

    EXPECT_EQ(a1, a2);
    EXPECT_NE(a1, b1);
    EXPECT_EQ(table.Size(), 2u);
}

// NT-02 snap 容差内合并，超出 snap 分开（不把很近的特征误并）
TEST(MeshNodeTable, SnapToleranceBands)
{
    BpxNsMesh::BpxNodeTable table(BpxNsMesh::BpxNodeTable::DefaultSnap);

    const BpxPoint3d origin(0.0, 0.0, 0.0);
    const BpxPoint3d inside(0.0, 0.0, 5e-8);   // 距原点 5e-8 < 1e-7
    const BpxPoint3d outside(0.0, 0.0, 2e-7); // 距原点 2e-7 > 1e-7

    EXPECT_EQ(table.InsertOrFind(origin), table.InsertOrFind(inside));
    EXPECT_NE(table.InsertOrFind(origin), table.InsertOrFind(outside));
    EXPECT_EQ(table.Size(), 2u);
}

// NT-03 焊接合并：共享边两节点只保留一份，三角形复用全局下标
TEST(MeshMergeWelded, SharedSeamNodesAreMerged)
{
    const BpxPoint3d p0(0.0, 0.0, 0.0);
    const BpxPoint3d p1(10.0, 0.0, 0.0);
    const BpxPoint3d p2(10.0, 10.0, 0.0);
    const BpxPoint3d p3(0.0, 10.0, 0.0);
    const BpxPoint3d p4(20.0, 0.0, 0.0);
    const BpxPoint3d p5(20.0, 10.0, 0.0);

    // 左面：p0 p1 p2 p3
    const BpxMesh left = MakeMesh(
        {p0, p1, p2, p3},
        {{0, 1, 2}, {0, 2, 3}});

    // 右面：局部 [p1, p4, p5, p2]，与左面共享 p1、p2
    const BpxMesh right = MakeMesh(
        {p1, p4, p5, p2},
        {{0, 1, 2}, {0, 2, 3}});

    const std::vector<const BpxMesh*> faces = {&left, &right};
    const BpxMesh merged = BpxNsMesh::MergeFaceMeshesWelded(
        faces, BpxNsMesh::BpxNodeTable::DefaultSnap);

    // 4 + 4 - 2 个共享节点 = 6；纯拼接会是 8
    EXPECT_EQ(merged.Nodes().size(), 6u);
    EXPECT_EQ(merged.Triangles().size(), 4u);

    // 焊接装配：位置全局共享，法向逐角保存；不再写逐节点法向。
    EXPECT_TRUE(merged.HasCornerNormals());
    EXPECT_EQ(merged.CornerNormals().size(), merged.Triangles().size() * 3u);
    EXPECT_FALSE(merged.HasNodeNormals());

    // 全局下标：p0=0, p1=1, p2=2, p3=3, p4=4, p5=5
    // 右面两个三角形必须复用 p1(1)、p2(2)，而不是另起一套重复下标。
    const BpxMeshTriangle& rightA = merged.Triangles()[2];
    const BpxMeshTriangle& rightB = merged.Triangles()[3];
    EXPECT_EQ(rightA.A, 1u);
    EXPECT_EQ(rightA.B, 4u);
    EXPECT_EQ(rightA.C, 5u);
    EXPECT_EQ(rightB.A, 1u);
    EXPECT_EQ(rightB.B, 5u);
    EXPECT_EQ(rightB.C, 2u);
}

// NT-04 折角两侧法向不同：位置共享，但角法向各自保留，不被混到同一节点法向
TEST(MeshMergeWelded, CreaseNormalsAreKeptPerCorner)
{
    const BpxPoint3d p0(0.0, 0.0, 0.0);
    const BpxPoint3d p1(10.0, 0.0, 0.0);
    const BpxPoint3d p2(10.0, 10.0, 0.0);
    const BpxPoint3d p3(0.0, 10.0, 0.0);
    const BpxPoint3d p4(20.0, 0.0, 0.0);
    const BpxPoint3d p5(20.0, 10.0, 0.0);

    const BpxMeshNormal nz(0.0, 0.0, 1.0);
    const BpxMeshNormal nx(1.0, 0.0, 0.0);

    BpxMesh left;
    left.AssignNodes({p0, p1, p2, p3});
    left.Triangles().push_back(BpxMeshTriangle{0, 1, 2});
    left.Triangles().push_back(BpxMeshTriangle{0, 2, 3});
    left.Normals().assign(4, nz);
    left.SetStatus(BpxMeshStatus::Ok);

    BpxMesh right;
    right.AssignNodes({p1, p4, p5, p2});
    right.Triangles().push_back(BpxMeshTriangle{0, 1, 2});
    right.Triangles().push_back(BpxMeshTriangle{0, 2, 3});
    right.Normals().assign(4, nx);
    right.SetStatus(BpxMeshStatus::Ok);

    const std::vector<const BpxMesh*> faces = {&left, &right};
    const BpxMesh merged = BpxNsMesh::MergeFaceMeshesWelded(
        faces, BpxNsMesh::BpxNodeTable::DefaultSnap);

    ASSERT_TRUE(merged.HasCornerNormals());

    // 左面两个三角形的三个角都是 +Z；右面两个都是 +X。
    for (std::size_t t = 0; t < 2; ++t)
    {
        for (int corner = 0; corner < 3; ++corner)
        {
            const BpxMeshNormal& n = merged.CornerNormals()[t * 3 + corner];
            EXPECT_FLOAT_EQ(n.Z(), 1.0f);
            EXPECT_FLOAT_EQ(n.X(), 0.0f);
        }
    }

    for (std::size_t t = 2; t < 4; ++t)
    {
        for (int corner = 0; corner < 3; ++corner)
        {
            const BpxMeshNormal& n = merged.CornerNormals()[t * 3 + corner];
            EXPECT_FLOAT_EQ(n.X(), 1.0f);
            EXPECT_FLOAT_EQ(n.Z(), 0.0f);
        }
    }
}

// NT-05 焊接合并仍继承第一个非 Ok、非 Empty 的降级状态
TEST(MeshMergeWelded, InheritsDegradedStatus)
{
    BpxMesh exact;
    exact.AssignNodes({BpxPoint3d(0.0, 0.0, 0.0), BpxPoint3d(10.0, 0.0, 0.0),
                       BpxPoint3d(0.0, 10.0, 0.0)});
    exact.Triangles().push_back(BpxMeshTriangle{0, 1, 2});
    exact.SetStatus(BpxMeshStatus::Ok);

    BpxMesh approximate;
    approximate.AssignNodes({BpxPoint3d(100.0, 0.0, 0.0),
                             BpxPoint3d(110.0, 0.0, 0.0),
                             BpxPoint3d(100.0, 10.0, 0.0)});
    approximate.Triangles().push_back(BpxMeshTriangle{0, 1, 2});
    approximate.SetStatus(BpxMeshStatus::UntrimmedFallback);

    const std::vector<const BpxMesh*> faces = {&exact, &approximate};
    const BpxMesh merged = BpxNsMesh::MergeFaceMeshesWelded(
        faces, BpxNsMesh::BpxNodeTable::DefaultSnap);

    EXPECT_EQ(merged.Status(), BpxMeshStatus::UntrimmedFallback);
}
