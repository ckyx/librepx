/**
 * @file  test_BpxShapeCheckAlgo.cpp
 * @brief BpxShapeCheckAlgo 诊断用例（SC-xx）
 *
 * 覆盖目标：
 *   1. 合法封闭四面体不产生问题；
 *   2. 空壳、开放边、非流形边、同面复用边、方向不一致能被定位；
 *   3. 两个只共享一个顶点的四面体在共享顶点处被判为蝴蝶结；
 *   4. ToString 汇总问题代码，合法时返回 valid。
 */
#include "BpxCircle3d.h"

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
#include "BpxMakeExtrusion.h"
#include "BpxShapeCheckAlgo.h"

#include "BpxLine3d.h"
#include "BpxPlaneSurface.h"
#include "BpxPoint3d.h"
#include "BpxTypedShape.h"
#include "BpxTpCoEdge.h"
#include "BpxTpEdge.h"
#include "BpxTpFace.h"
#include "BpxTpGraph.h"
#include "BpxTpIndex.h"
#include "BpxTpShell.h"
#include "BpxTpSolid.h"
#include "BpxTpStorage.h"
#include "BpxTpVertex.h"
#include "BpxTpWire.h"
#include "BpxVector3d.h"

#include <gtest/gtest.h>

#include <stdexcept>
#include <vector>

namespace
{
/// 一个小型拓扑夹具：按顶点编号建边、按顶点环建面。
struct TopoFixture
{
    BpxTpStorage storage;
    std::vector<BpxVertexId> vertices;
    std::vector<BpxEdgeId> edges;

    BpxVertexId AddVertex(double x, double y, double z)
    {
        const BpxVertexId id =
            storage.CreateVertex(BpxPoint3d(x, y, z)).Id();
        vertices.push_back(id);
        return id;
    }

    BpxTpVertex& V(BpxVertexId id)
    {
        return *storage.FindVertex(id);
    }

    BpxTpEdge& E(BpxEdgeId id)
    {
        return *storage.FindEdge(id);
    }

    BpxEdgeId AddEdge(BpxVertexId a, BpxVertexId b)
    {
        const BpxPoint3d origin = V(a).Point();
        const BpxPoint3d target = V(b).Point();

        const BpxVector3d direction(target.X() - origin.X(),
                                    target.Y() - origin.Y(),
                                    target.Z() - origin.Z());

        const BpxEdgeId id =
            storage.CreateEdge(BpxMakeHandle<BpxLine3d>(origin, direction),
                               V(a),
                               V(b),
                               0.0,
                               1.0,
                               BpxEdgeOrientation::Forward,
                               1e-6)
                .Id();
        edges.push_back(id);
        return id;
    }

    BpxEdgeId EdgeBetween(BpxVertexId a, BpxVertexId b)
    {
        for (BpxEdgeId id : edges)
        {
            BpxTpEdge& edge = E(id);

            const bool sameOrder =
                &edge.StartVertex() == &V(a) && &edge.EndVertex() == &V(b);
            const bool reversed =
                &edge.StartVertex() == &V(b) && &edge.EndVertex() == &V(a);

            if (sameOrder || reversed)
            {
                return id;
            }
        }

        throw std::logic_error("fixture bug: no edge between the two vertices");
    }

    /// 按顶点序列装配一个面；CoEdge 方向由当前顶点是否为边起点自动推断。
    const BpxTpFace& AddFace(BpxTpShell& shell,
                             const std::vector<BpxVertexId>& loop,
                             FaceOrientation orientation =
                                 FaceOrientation::Forward)
    {
        BpxTpWire& wire = storage.CreateWire();

        for (std::size_t i = 0; i < loop.size(); ++i)
        {
            const BpxVertexId from = loop[i];
            const BpxVertexId to = loop[(i + 1) % loop.size()];

            BpxTpEdge& edge = E(EdgeBetween(from, to));

            const CoEdgeOrientation direction =
                &edge.StartVertex() == &V(from)
                    ? CoEdgeOrientation::Forward
                    : CoEdgeOrientation::Reversed;

            BpxTpCoEdge& coEdge = storage.CreateCoEdge(edge, direction);
            wire.AddCoEdge(coEdge);
        }

        BpxTpFace& face = storage.CreateFace(
            BpxMakeHandle<BpxPlaneSurface>(BpxPoint3d(0.0, 0.0, 0.0),
                                          BpxVector3d(1.0, 0.0, 0.0),
                                          BpxVector3d(0.0, 1.0, 0.0)),
            wire,
            orientation);

        shell.AddFace(face);
        return face;
    }
};

struct Tetra
{
    TopoFixture& fixture;
    BpxVertexId v0 = 0;
    BpxVertexId v1 = 0;
    BpxVertexId v2 = 0;
    BpxVertexId v3 = 0;

    explicit Tetra(TopoFixture& f) : fixture(f)
    {
        v0 = fixture.AddVertex(0.0, 0.0, 0.0);
        v1 = fixture.AddVertex(10.0, 0.0, 0.0);
        v2 = fixture.AddVertex(0.0, 10.0, 0.0);
        v3 = fixture.AddVertex(0.0, 0.0, 10.0);

        fixture.AddEdge(v0, v1);
        fixture.AddEdge(v0, v2);
        fixture.AddEdge(v0, v3);
        fixture.AddEdge(v1, v2);
        fixture.AddEdge(v1, v3);
        fixture.AddEdge(v2, v3);
    }

    void AddTo(BpxTpShell& shell)
    {
        fixture.AddFace(shell, {v0, v1, v2});
        fixture.AddFace(shell, {v0, v2, v3});
        fixture.AddFace(shell, {v0, v3, v1});
        fixture.AddFace(shell, {v1, v3, v2});
    }
};

/// 两个只共享 v0 的四面体：边级全部合法，但 v0 的 link 图是两个环。
void BuildTwoTetrahedra(TopoFixture& fixture, BpxTpShell& shell)
{
    const BpxVertexId v0 = fixture.AddVertex(0.0, 0.0, 0.0);

    const BpxVertexId a1 = fixture.AddVertex(10.0, 0.0, 0.0);
    const BpxVertexId a2 = fixture.AddVertex(0.0, 10.0, 0.0);
    const BpxVertexId a3 = fixture.AddVertex(0.0, 0.0, 10.0);

    const BpxVertexId b1 = fixture.AddVertex(-10.0, 0.0, 0.0);
    const BpxVertexId b2 = fixture.AddVertex(0.0, -10.0, 0.0);
    const BpxVertexId b3 = fixture.AddVertex(0.0, 0.0, -10.0);

    for (BpxVertexId vertex : {a1, a2, a3, b1, b2, b3})
    {
        fixture.AddEdge(v0, vertex);
    }

    fixture.AddEdge(a1, a2);
    fixture.AddEdge(a1, a3);
    fixture.AddEdge(a2, a3);

    fixture.AddEdge(b1, b2);
    fixture.AddEdge(b1, b3);
    fixture.AddEdge(b2, b3);

    fixture.AddFace(shell, {v0, a1, a2});
    fixture.AddFace(shell, {v0, a2, a3});
    fixture.AddFace(shell, {v0, a3, a1});
    fixture.AddFace(shell, {a1, a3, a2});

    fixture.AddFace(shell, {v0, b1, b2});
    fixture.AddFace(shell, {v0, b2, b3});
    fixture.AddFace(shell, {v0, b3, b1});
    fixture.AddFace(shell, {b1, b3, b2});
}
}  // namespace

// SC-01 合法封闭四面体：没有边/顶点级问题
TEST(ShapeCheck, ClosedTetrahedronIsValid)
{
    TopoFixture fixture;
    BpxTpShell shell(1);
    Tetra tetra(fixture);
    tetra.AddTo(shell);

    const BpxShapeCheckReport report = BpxShapeCheckAlgo::Check(shell);

    EXPECT_TRUE(report.IsValid());
    EXPECT_EQ(report.IssueCount(), 0u);
    EXPECT_EQ(report.ToString(), "valid");
}

// SC-01b 真实建模结果：方形 Wire 拉伸成体后应通过全部检查
TEST(ShapeCheck, ExtrudedSquareSolidIsValid)
{
    BpxShape maker = MakeWire({
        BpxPoint3d(0.0, 0.0, 0.0),
        BpxPoint3d(10.0, 0.0, 0.0),
        BpxPoint3d(10.0, 10.0, 0.0),
        BpxPoint3d(0.0, 10.0, 0.0),
    }, true);

    const BpxShape wire = maker;
    const BpxMakeExtrusion extruder(wire, BpxVector3d(0.0, 0.0, 10.0), 10.0);
    const auto extruded = extruder.Make();

    ASSERT_TRUE(extruded) << BpxStatusMessage(extruded.Status());

    const BpxShapeCheckReport report = BpxShapeCheckAlgo::Check(*extruded.Value());
    EXPECT_TRUE(report.IsValid()) << report.ToString();
}

// SC-01c 整圆单边轮廓：侧面会出现一条同面使用两次的缝边
TEST(ShapeCheck, ExtrudedFullCircleSeamIsValid)
{
    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();
    BpxTpStorage& storage = graph->Storage();

    BpxTpVertex& seamVertex =
        storage.CreateVertex(BpxPoint3d(10.0, 0.0, 0.0));
    BpxHandle<BpxTpVertex> vertex(&seamVertex);

    BpxCircle3d circle(BpxPoint3d(0.0, 0.0, 0.0),
                       BpxVector3d(0.0, 0.0, 1.0),
                       BpxVector3d(1.0, 0.0, 0.0),
                       10.0);

    BpxTpEdge& circleEdge = storage.CreateEdge(
        circle.Clone(),
        vertex,
        vertex,
        0.0,
        6.283185307179586,
        BpxOrientation::Forward,
        1e-7);

    BpxTpWire& profileWire = storage.CreateWire();
    BpxTpCoEdge& circleUse = storage.CreateCoEdge(
        circleEdge, BpxOrientation::Forward);
    storage.AddCoEdge(profileWire, circleUse);

    BpxShape profile(std::move(graph), &profileWire);

    const BpxMakeExtrusion extruder(
        profile, BpxVector3d(0.0, 0.0, 5.0), 5.0);
    const auto extruded = extruder.Make();

    ASSERT_TRUE(extruded) << BpxStatusMessage(extruded.Status());

    const BpxTpSolid& solid = *extruded.Value();
    const BpxTpShell& shell = solid.OuterShell();

    EXPECT_EQ(shell.FaceCount(), 3u);

    BpxTpIndex index;
    index.Rebuild(shell);
    EXPECT_TRUE(index.IsClosedManifoldShell(shell));

    const BpxShapeCheckReport report = BpxShapeCheckAlgo::Check(solid);
    EXPECT_TRUE(report.IsValid()) << report.ToString();
    EXPECT_FALSE(report.Has(BpxShapeCheckCode::EdgeReusedBySameFace));

    // 侧面缝边应被同一张面的两个 CoEdge 使用，且两个方向相反
    const BpxTpFace& side = shell.GetFace(0);
    ASSERT_EQ(side.OuterWire().CoEdgeCount(), 4u);

    const BpxTpCoEdge& first = side.OuterWire().GetCoEdge(1);
    const BpxTpCoEdge& second = side.OuterWire().GetCoEdge(3);
    EXPECT_EQ(&first.GetEdge(), &second.GetEdge());
    EXPECT_NE(first.Orientation(), second.Orientation());
}

// SC-02 空壳：直接给出 EmptyShell
TEST(ShapeCheck, EmptyShellIsReported)
{
    BpxTpShell shell(1);

    const BpxShapeCheckReport report = BpxShapeCheckAlgo::Check(shell);

    EXPECT_FALSE(report.IsValid());
    EXPECT_TRUE(report.Has(BpxShapeCheckCode::EmptyShell));
    EXPECT_EQ(report.Count(BpxShapeCheckCode::EmptyShell), 1u);
}

// SC-03 单个三角形面：三条边各只用一次
TEST(ShapeCheck, SingleFaceReportsOpenEdges)
{
    TopoFixture fixture;
    BpxTpShell shell(1);
    const BpxVertexId v0 = fixture.AddVertex(0.0, 0.0, 0.0);
    const BpxVertexId v1 = fixture.AddVertex(10.0, 0.0, 0.0);
    const BpxVertexId v2 = fixture.AddVertex(0.0, 10.0, 0.0);

    fixture.AddEdge(v0, v1);
    fixture.AddEdge(v1, v2);
    fixture.AddEdge(v2, v0);
    fixture.AddFace(shell, {v0, v1, v2});

    const BpxShapeCheckReport report = BpxShapeCheckAlgo::Check(shell);

    EXPECT_FALSE(report.IsValid());
    EXPECT_TRUE(report.Has(BpxShapeCheckCode::OpenEdge));
    EXPECT_EQ(report.Count(BpxShapeCheckCode::OpenEdge), 3u);
}

// SC-04 同一闭合环被两个面以相同走向使用：方向不一致
TEST(ShapeCheck, SameDirectionFacesAreRejected)
{
    TopoFixture fixture;
    BpxTpShell shell(1);
    const BpxVertexId v0 = fixture.AddVertex(0.0, 0.0, 0.0);
    const BpxVertexId v1 = fixture.AddVertex(10.0, 0.0, 0.0);
    const BpxVertexId v2 = fixture.AddVertex(0.0, 10.0, 0.0);

    fixture.AddEdge(v0, v1);
    fixture.AddEdge(v1, v2);
    fixture.AddEdge(v2, v0);

    fixture.AddFace(shell, {v0, v1, v2});
    fixture.AddFace(shell, {v0, v1, v2});

    const BpxShapeCheckReport report = BpxShapeCheckAlgo::Check(shell);

    EXPECT_FALSE(report.IsValid());
    EXPECT_TRUE(report.Has(BpxShapeCheckCode::EdgeOrientationMismatch));
    EXPECT_EQ(report.Count(BpxShapeCheckCode::EdgeOrientationMismatch), 3u);
}

// SC-05 同一条边被三个面使用：非流形边
TEST(ShapeCheck, ThreeFacesOnOneEdgeAreNonManifold)
{
    TopoFixture fixture;
    BpxTpShell shell(1);
    const BpxVertexId v0 = fixture.AddVertex(0.0, 0.0, 0.0);
    const BpxVertexId v1 = fixture.AddVertex(10.0, 0.0, 0.0);
    const BpxVertexId v2 = fixture.AddVertex(0.0, 10.0, 0.0);

    fixture.AddEdge(v0, v1);
    fixture.AddEdge(v1, v2);
    fixture.AddEdge(v2, v0);

    fixture.AddFace(shell, {v0, v1, v2});
    fixture.AddFace(shell, {v0, v1, v2});
    fixture.AddFace(shell, {v0, v1, v2});

    const BpxShapeCheckReport report = BpxShapeCheckAlgo::Check(shell);

    EXPECT_FALSE(report.IsValid());
    EXPECT_TRUE(report.Has(BpxShapeCheckCode::NonManifoldEdge));
}

// SC-06 两个四面体只共享一个顶点：边级合法，但共享顶点是蝴蝶结
TEST(ShapeCheck, TwoTetrahedraSharingOneVertexAreNonManifold)
{
    TopoFixture fixture;
    BpxTpShell shell(1);
    BuildTwoTetrahedra(fixture, shell);

    const BpxShapeCheckReport report = BpxShapeCheckAlgo::Check(shell);

    EXPECT_FALSE(report.IsValid());
    EXPECT_TRUE(report.Has(BpxShapeCheckCode::NonManifoldVertex));
    EXPECT_EQ(report.Count(BpxShapeCheckCode::NonManifoldVertex), 1u);
    EXPECT_FALSE(report.Has(BpxShapeCheckCode::OpenEdge));
    EXPECT_FALSE(report.Has(BpxShapeCheckCode::NonManifoldEdge));
}

