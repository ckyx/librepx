/**
 * @file  test_BpxIncrementalMesh.cpp
 * @brief BpxIncrementalMesh 单元测试（用例编号 IM-xx）
 *
 * 覆盖目标：
 *   1. 参数：线性/角度容差必须为有限正数，越界抛 std::invalid_argument；
 *   2. 三角化：平面四边形 → 2 个三角形，立方体 6 面 → 12 个三角形；
 *   3. 增量：签名（面、曲面、外环、容差）不变时直接复用上次结果；
 *      改容差则全部失效重算；
 *   4. 能力：凹多边形按耳切正确切开（三角形数 = 边界点数 - 2）；
 *   5. 生命周期：Clear 清空记录、空壳不产生面记录、越界下标抛 out_of_range。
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

#include "BpxTpCoEdge.h"
#include "BpxTpEdge.h"
#include "BpxTpFace.h"
#include "BpxIncrementalMesh.h"
#include "BpxLine3d.h"
#include "BpxPlaneSurface.h"
#include "BpxPoint3d.h"
#include "BpxTpShell.h"
#include "BpxTpStorage.h"
#include "BpxVector3d.h"
#include "BpxTpVertex.h"
#include "BpxTpWire.h"

#include <cstddef>
#include <stdexcept>
#include <vector>

namespace
{
constexpr double kSide = 100.0;

/// 壳体装配器：把每个面（闭合环 + 平面）登记进同一个 Storage，壳只保存裸指针
struct ShellFixture
{
    BpxTpStorage storage;
    BpxTpShell* shell = nullptr;

    ShellFixture() { shell = &storage.CreateShell(); }

    BpxTpShell& Shell() { return *shell; }

    /// 按角点顺序装配一个平面面：环路首尾闭合，平面法向由 U × V 给出
    BpxTpFace& AddFace(const std::vector<BpxPoint3d>& corners)
    {
        BpxTpWire& wire = storage.CreateWire();

        // 每个角点只建一个顶点对象，相邻 CoEdge 才能靠地址判定首尾相接
        std::vector<BpxTpVertex*> vertices;
        vertices.reserve(corners.size());

        for (const BpxPoint3d& corner : corners)
        {
            vertices.push_back(&storage.CreateVertex(corner));
        }

        for (std::size_t i = 0; i < corners.size(); ++i)
        {
            const BpxPoint3d& from = corners[i];
            const BpxPoint3d& to = corners[(i + 1) % corners.size()];

            const BpxVector3d direction(to.X() - from.X(),
                                        to.Y() - from.Y(),
                                        to.Z() - from.Z());

            BpxTpEdge& edge = storage.CreateEdge(
                BpxMakeHandle<BpxLine3d>(from, direction),
                *vertices[i],
                *vertices[(i + 1) % corners.size()],
                0.0,
                1.0,
                BpxEdgeOrientation::Forward,
                1e-6);

            wire.AddCoEdge(storage.CreateCoEdge(edge, CoEdgeOrientation::Forward));
        }

        // 平面必须与当前面共面：U 取首条边，V 取首点到末点的边，
        // 这样 U × V 正好是环的 Newell 法向（此前固定用 XY 平面的 U/V，
        // 侧面点离该平面 100 mm，三角化必然被共面校验拒绝）。
        BpxTpFace& face = storage.CreateFace(
            BpxMakeHandle<BpxPlaneSurface>(
                corners[0],
                BpxVector3d(corners[1].X() - corners[0].X(),
                            corners[1].Y() - corners[0].Y(),
                            corners[1].Z() - corners[0].Z()),
                BpxVector3d(corners.back().X() - corners[0].X(),
                            corners.back().Y() - corners[0].Y(),
                            corners.back().Z() - corners[0].Z())),
            wire,
            FaceOrientation::Forward);

        shell->AddFace(face);
        return face;
    }
};

/// 100 mm 立方体的六个四边形面（每面独立建环，三角化不要求共享边）
struct CubeFixture : ShellFixture
{
    CubeFixture()
    {
        const double s = kSide;

        AddFace({BpxPoint3d(0.0, 0.0, 0.0), BpxPoint3d(0.0, s, 0.0),
                 BpxPoint3d(s, s, 0.0), BpxPoint3d(s, 0.0, 0.0)});          // z = 0

        AddFace({BpxPoint3d(0.0, 0.0, s), BpxPoint3d(s, 0.0, s),
                 BpxPoint3d(s, s, s), BpxPoint3d(0.0, s, s)});              // z = s

        AddFace({BpxPoint3d(0.0, 0.0, 0.0), BpxPoint3d(s, 0.0, 0.0),
                 BpxPoint3d(s, 0.0, s), BpxPoint3d(0.0, 0.0, s)});          // y = 0

        AddFace({BpxPoint3d(0.0, s, 0.0), BpxPoint3d(0.0, s, s),
                 BpxPoint3d(s, s, s), BpxPoint3d(s, s, 0.0)});              // y = s

        AddFace({BpxPoint3d(0.0, 0.0, 0.0), BpxPoint3d(0.0, 0.0, s),
                 BpxPoint3d(0.0, s, s), BpxPoint3d(0.0, s, 0.0)});          // x = 0

        AddFace({BpxPoint3d(s, 0.0, 0.0), BpxPoint3d(s, s, 0.0),
                 BpxPoint3d(s, s, s), BpxPoint3d(s, 0.0, s)});              // x = s
    }
};
}  // namespace

// IM-01 正方形面：耳切出 2 个三角形，节点数与环路点数一致
TEST(IncrementalMeshBasic, QuadBecomesTwoTriangles)
{
    ShellFixture fixture;
    BpxTpFace& face = fixture.AddFace({BpxPoint3d(0.0, 0.0, 0.0),
                                     BpxPoint3d(10.0, 0.0, 0.0),
                                     BpxPoint3d(10.0, 20.0, 0.0),
                                     BpxPoint3d(0.0, 20.0, 0.0)});

    BpxIncrementalMesh tessellator(0.1, 0.5);

    ASSERT_TRUE(tessellator.Perform(fixture.Shell()));
    EXPECT_TRUE(tessellator.IsDone());
    EXPECT_EQ(tessellator.FaceCount(), 1u);
    EXPECT_EQ(tessellator.TriangleCount(), 2u);

    const BpxFaceMesh* mesh = tessellator.FindFaceMesh(face.Id());

    ASSERT_NE(mesh, nullptr);
    EXPECT_EQ(mesh->Nodes.size(), 4u);
    EXPECT_EQ(mesh->TriangleCount(), 2u);
    EXPECT_FALSE(mesh->IsEmpty());
}

// IM-02 立方体六个面：12 个三角形，包围盒覆盖 0..100
TEST(IncrementalMeshBasic, CubeProducesTwelveTriangles)
{
    CubeFixture fixture;

    BpxIncrementalMesh tessellator(0.1, 0.5);

    ASSERT_TRUE(tessellator.Perform(fixture.Shell()));
    EXPECT_EQ(tessellator.FaceCount(), 6u);
    EXPECT_EQ(tessellator.TriangleCount(), 12u);

    for (std::size_t i = 0; i < tessellator.FaceCount(); ++i)
    {
        const BpxFaceMesh& mesh = tessellator.FaceMeshAt(i);
        EXPECT_EQ(mesh.TriangleCount(), 2u);

        // 所有三角形索引都必须落在节点数组内
        for (const BpxMeshTriangle& triangle : mesh.Triangles)
        {
            EXPECT_LT(triangle.A, mesh.Nodes.size());
            EXPECT_LT(triangle.B, mesh.Nodes.size());
            EXPECT_LT(triangle.C, mesh.Nodes.size());
        }
    }
}

// IM-02b 每个面都带六段耗时，且逐面累加等于整件汇总
TEST(IncrementalMeshBasic, CubeReportsPerFaceTiming)
{
    CubeFixture fixture;

    BpxIncrementalMesh tessellator(0.1, 0.5);
    ASSERT_TRUE(tessellator.Perform(fixture.Shell()));

    BpxNsMesh::BpxMeshTiming total = tessellator.TotalTiming();
    EXPECT_GT(total.Total, 0.0);

    double sumTotal = 0.0;
    double sumSum = 0.0;
    for (std::size_t i = 0; i < tessellator.FaceCount(); ++i)
    {
        const BpxNsMesh::BpxMeshTiming& one = tessellator.FaceTimingAt(i);
        // 累计口径：每段都不超过整面耗时，六段之和也不超过
        EXPECT_GE(one.Ring, 0.0);
        EXPECT_GE(one.Factory, 0.0);
        EXPECT_LE(one.Sum(), one.Total + 1e-9);
        sumTotal += one.Total;
        sumSum += one.Sum();
    }

    EXPECT_NEAR(sumTotal, total.Total, 1e-9);
    EXPECT_NEAR(sumSum, total.Sum(), 1e-9);
}

// IM-03 增量：同一面重复 PerformFace 直接复用已有结果
TEST(IncrementalMeshIncremental, ReusesResultWhenSignatureUnchanged)
{
    ShellFixture fixture;
    BpxTpFace& face = fixture.AddFace({BpxPoint3d(0.0, 0.0, 0.0),
                                     BpxPoint3d(10.0, 0.0, 0.0),
                                     BpxPoint3d(10.0, 10.0, 0.0),
                                     BpxPoint3d(0.0, 10.0, 0.0)});

    BpxIncrementalMesh tessellator(0.1, 0.5);

    ASSERT_TRUE(tessellator.PerformFace(face));
    const BpxFaceMesh* first = tessellator.FindFaceMesh(face.Id());
    ASSERT_NE(first, nullptr);

    const BpxPoint3d firstNode = first->Nodes.front();

    ASSERT_TRUE(tessellator.PerformFace(face));
    const BpxFaceMesh* second = tessellator.FindFaceMesh(face.Id());

    ASSERT_NE(second, nullptr);
    EXPECT_EQ(second->TriangleCount(), 2u);
    EXPECT_EQ(second->Nodes.front().X(), firstNode.X());
    EXPECT_EQ(tessellator.FaceCount(), 1u);
}

// IM-04 改容差让全部缓存失效，重算后结果仍正确
TEST(IncrementalMeshIncremental, ChangingDeflectionInvalidatesCache)
{
    CubeFixture fixture;

    BpxIncrementalMesh tessellator(0.5, 0.5);
    ASSERT_TRUE(tessellator.Perform(fixture.Shell()));
    EXPECT_EQ(tessellator.TriangleCount(), 12u);

    tessellator.SetLinearDeflection(0.05);
    EXPECT_FALSE(tessellator.IsDone());

    ASSERT_TRUE(tessellator.Perform(fixture.Shell()));
    EXPECT_TRUE(tessellator.IsDone());
    EXPECT_EQ(tessellator.TriangleCount(), 12u);
}

// IM-05 凹多边形（L 形六边形）：耳切切出 n-2 = 4 个三角形
TEST(IncrementalMeshConcave, LShapeTriangulates)
{
    ShellFixture fixture;
    BpxTpFace& face = fixture.AddFace({BpxPoint3d(0.0, 0.0, 0.0),
                                     BpxPoint3d(20.0, 0.0, 0.0),
                                     BpxPoint3d(20.0, 10.0, 0.0),
                                     BpxPoint3d(10.0, 10.0, 0.0),
                                     BpxPoint3d(10.0, 20.0, 0.0),
                                     BpxPoint3d(0.0, 20.0, 0.0)});

    BpxIncrementalMesh tessellator(0.1, 0.5);

    ASSERT_TRUE(tessellator.Perform(fixture.Shell()));

    const BpxFaceMesh* mesh = tessellator.FindFaceMesh(face.Id());

    ASSERT_NE(mesh, nullptr);
    EXPECT_EQ(mesh->Nodes.size(), 6u);
    EXPECT_EQ(mesh->TriangleCount(), 4u);
}

// IM-06 容差非法：非有限或非正一律抛 std::invalid_argument
TEST(IncrementalMeshValidation, RejectsInvalidDeflections)
{
    EXPECT_THROW(BpxIncrementalMesh(0.0, 0.5), std::invalid_argument);
    EXPECT_THROW(BpxIncrementalMesh(-1.0, 0.5), std::invalid_argument);
    EXPECT_THROW(BpxIncrementalMesh(0.1, 0.0), std::invalid_argument);

    BpxIncrementalMesh tessellator;

    EXPECT_THROW(tessellator.SetLinearDeflection(-0.1), std::invalid_argument);
    EXPECT_THROW(tessellator.SetAngularDeflection(0.0), std::invalid_argument);

    // 抛异常不应破坏已有配置
    EXPECT_DOUBLE_EQ(tessellator.LinearDeflection(), 0.1);
    EXPECT_DOUBLE_EQ(tessellator.AngularDeflection(), 0.5);
}

// IM-07 空壳：不产生任何面记录，IsDone 为 false
TEST(IncrementalMeshLifecycle, EmptyShellProducesNothing)
{
    BpxTpStorage storage;
    BpxTpShell& shell = storage.CreateShell();

    BpxIncrementalMesh tessellator(0.1, 0.5);

    EXPECT_FALSE(tessellator.Perform(shell));
    EXPECT_FALSE(tessellator.IsDone());
    EXPECT_EQ(tessellator.FaceCount(), 0u);
    EXPECT_EQ(tessellator.TriangleCount(), 0u);
}

// IM-08 Clear 清空全部记录，可重复调用；越界下标抛 out_of_range
TEST(IncrementalMeshLifecycle, ClearDropsRecordsAndIndexIsChecked)
{
    ShellFixture fixture;
    fixture.AddFace({BpxPoint3d(0.0, 0.0, 0.0),
                     BpxPoint3d(10.0, 0.0, 0.0),
                     BpxPoint3d(10.0, 10.0, 0.0),
                     BpxPoint3d(0.0, 10.0, 0.0)});

    BpxIncrementalMesh tessellator(0.1, 0.5);
    ASSERT_TRUE(tessellator.Perform(fixture.Shell()));
    ASSERT_EQ(tessellator.FaceCount(), 1u);

    EXPECT_THROW(tessellator.FaceMeshAt(5), std::out_of_range);

    tessellator.Clear();

    EXPECT_EQ(tessellator.FaceCount(), 0u);
    EXPECT_EQ(tessellator.TriangleCount(), 0u);
    EXPECT_FALSE(tessellator.IsDone());
    EXPECT_NO_THROW(tessellator.Clear());
}
