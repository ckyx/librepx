/**
 * @file    test_BpxMakeExtrusion.cpp
 * @brief   平面闭合线框/面带孔拉伸、共享拓扑、非法输入与 .bpx 往返
 */
#include "BpxBPXReader.h"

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
#include "BpxBPXWriter.h"
#include "BpxCircle2d.h"
#include "BpxCircle3d.h"
#include "BpxLine2d.h"
#include "BpxPoint2d.h"
#include "BpxMakeExtrusion.h"
#include "BpxLinearSweepSurface.h"
#include "BpxPlaneSurface.h"
#include "BpxTypedShape.h"
#include "BpxTpFace.h"
#include "BpxTpGraph.h"
#include "BpxTpShell.h"
#include "BpxTpSolid.h"
#include "BpxTpStorage.h"
#include "BpxTpEdge.h"
#include "BpxTpCoEdge.h"
#include "BpxTpVertex.h"
#include "BpxTpWire.h"
#include "BpxTranslatedCurve3d.h"

#include <gtest/gtest.h>

#include <cstdio>
#include <filesystem>
#include <string>

namespace
{
BpxShape MakeRectangleWire(
    double x0,
    double y0,
    double x1,
    double y1,
    double z = 0.0)
{
    BpxShape maker = MakeWire({
        BpxPoint3d(x0, y0, z),
        BpxPoint3d(x1, y0, z),
        BpxPoint3d(x1, y1, z),
        BpxPoint3d(x0, y1, z),
    }, true);

    return maker;
}
}  // namespace

TEST(BpxMakeExtrusion, SquareWireProducesClosedSolid)
{
    const BpxShape profile = MakeRectangleWire(0.0, 0.0, 10.0, 20.0);

    BpxMakeExtrusion extruder(
        profile, BpxVector3d(0.0, 0.0, 1.0), 5.0);

    const BpxResult<BpxSolid> result = extruder.Make();
    ASSERT_TRUE(result);
    ASSERT_EQ(result.Value().Shape().ShapeType(), BpxShapeType::Solid);

    const BpxTpSolid& solid = *result.Value().Data();
    const BpxTpShell& shell = solid.OuterShell();
    ASSERT_EQ(shell.FaceCount(), 6u);

    const BpxTpStorage& storage =
        result.Value().Shape().Rep()->Storage();

    EXPECT_EQ(storage.VertexCount(), 8u);
    EXPECT_EQ(storage.EdgeCount(), 12u);
    EXPECT_EQ(storage.CoEdgeCount(), 24u);
    EXPECT_EQ(storage.WireCount(), 6u);
    EXPECT_EQ(storage.FaceCount(), 6u);
    EXPECT_EQ(storage.ShellCount(), 1u);
    EXPECT_EQ(storage.SolidCount(), 1u);

    // 底面在外侧，顶面在 z=5
    const BpxTpFace& topFace = shell.GetFace(shell.FaceCount() - 1);
    const BpxPlaneSurface* topPlane =
        dynamic_cast<const BpxPlaneSurface*>(&topFace.Surface());
    ASSERT_NE(topPlane, nullptr);
    EXPECT_DOUBLE_EQ(topPlane->Origin().Z(), 5.0);

    const BpxTpWire& topWire = topFace.OuterWire();
    for (std::size_t i = 0; i < topWire.CoEdgeCount(); ++i)
    {
        const BpxTpCoEdge& coEdge = topWire.GetCoEdge(i);
        EXPECT_DOUBLE_EQ(
            coEdge.GetEdge().Curve().Value(
                coEdge.GetEdge().FirstParameter()).Z(),
            5.0);
    }

    // 侧面几何是线性拉伸曲面
    const BpxTpFace& sideFace = shell.GetFace(0);
    EXPECT_NE(
        dynamic_cast<const BpxLinearSweepSurface*>(
            &sideFace.Surface()),
        nullptr);

    // 底/顶盖现在也应带 pcurve：每条盖边在参数域内是直线
    for (std::size_t f = shell.FaceCount() - 2;
         f < shell.FaceCount(); ++f)
    {
        const BpxTpFace& cap = shell.GetFace(f);
        ASSERT_TRUE(cap.HasPCurves());

        for (std::size_t i = 0; i < cap.OuterWire().CoEdgeCount(); ++i)
        {
            const BpxTpCoEdge& coEdge =
                cap.OuterWire().GetCoEdge(i);
            ASSERT_TRUE(coEdge.HasPCurve());
            EXPECT_NE(
                dynamic_cast<const BpxLine2d*>(coEdge.PCurve()),
                nullptr);

            const BpxTpEdge& edge = coEdge.GetEdge();
            double u = 0.0;
            double v = 0.0;
            ASSERT_TRUE(cap.Surface().Project(
                edge.Curve().Value(edge.FirstParameter()), u, v));

            const BpxPoint2d value =
                coEdge.PCurve()->Value(edge.FirstParameter());
            EXPECT_NEAR(value.U(), u, 1e-9);
            EXPECT_NEAR(value.V(), v, 1e-9);
        }
    }
}

TEST(BpxMakeExtrusion, FaceWithHoleSharesBottomAndTopEdges)
{
    const BpxShape outer = MakeRectangleWire(0.0, 0.0, 20.0, 20.0);
    const BpxShape inner = MakeRectangleWire(6.0, 6.0, 14.0, 14.0);

    BpxShape faceMaker = MakeFace(
        BpxMakeHandle<BpxPlaneSurface>(
            BpxPoint3d(0.0, 0.0, 0.0),
            BpxVector3d(1.0, 0.0, 0.0),
            BpxVector3d(0.0, 1.0, 0.0)),
        outer,
        {inner});

    ASSERT_FALSE(faceMaker.IsNull());

    BpxMakeExtrusion extruder(
        faceMaker,
        BpxVector3d(0.0, 0.0, 1.0),
        4.0);

    const BpxResult<BpxSolid> result = extruder.Make();
    ASSERT_TRUE(result);

    const BpxTpSolid& solid = *result.Value().Data();
    const BpxTpShell& shell = solid.OuterShell();
    ASSERT_EQ(shell.FaceCount(), 10u);

    const BpxTpFace& bottom = shell.GetFace(
        shell.FaceCount() - 2);
    const BpxTpFace& top = shell.GetFace(
        shell.FaceCount() - 1);

    ASSERT_EQ(bottom.InnerWireCount(), 1u);
    ASSERT_EQ(top.InnerWireCount(), 1u);

    const BpxTpStorage& storage =
        result.Value().Shape().Rep()->Storage();

    EXPECT_EQ(storage.VertexCount(), 16u);
    EXPECT_EQ(storage.EdgeCount(), 24u);
    EXPECT_EQ(storage.CoEdgeCount(), 48u);
    EXPECT_EQ(storage.WireCount(), 12u);
    EXPECT_EQ(storage.FaceCount(), 10u);

    // 底面任一外环边应与侧面共享，邻接面数为 2
    const BpxTpEdge& sharedEdge =
        bottom.OuterWire().GetCoEdge(0).GetEdge();
    const std::vector<const BpxTpFace*> adjacentFaces =
        result.Value().Shape().Rep()->Index()
            .FindAdjacentFaces(sharedEdge);
    EXPECT_EQ(adjacentFaces.size(), 2u);
}

TEST(BpxMakeExtrusion, ExtrudesCurvedProfileWithTwoHalfCircleEdges)
{
    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();
    BpxTpStorage& storage = graph->Storage();

    BpxTpVertex& v0 = storage.CreateVertex(
        BpxPoint3d(10.0, 0.0, 0.0));
    BpxTpVertex& v1 = storage.CreateVertex(
        BpxPoint3d(-10.0, 0.0, 0.0));

    BpxHandle<BpxTpVertex> start(&v0);
    BpxHandle<BpxTpVertex> end(&v1);

    BpxCircle3d circle(
        BpxPoint3d(0.0, 0.0, 0.0),
        BpxVector3d(0.0, 0.0, 1.0),
        BpxVector3d(1.0, 0.0, 0.0),
        10.0);

    BpxTpEdge& lower = storage.CreateEdge(
        circle.Clone(), start, end,
        0.0, 3.141592653589793,
        BpxOrientation::Forward, 1e-7);
    BpxTpEdge& upper = storage.CreateEdge(
        circle.Clone(), end, start,
        3.141592653589793, 6.283185307179586,
        BpxOrientation::Forward, 1e-7);

    BpxTpWire& wire = storage.CreateWire();
    BpxTpCoEdge& lowerUse = storage.CreateCoEdge(
        lower, BpxOrientation::Forward);
    BpxTpCoEdge& upperUse = storage.CreateCoEdge(
        upper, BpxOrientation::Forward);
    storage.AddCoEdge(wire, lowerUse);
    storage.AddCoEdge(wire, upperUse);

    BpxShape profile(std::move(graph), &wire);

    BpxMakeExtrusion extruder(
        profile, BpxVector3d(0.0, 0.0, 1.0), 6.0);
    const BpxResult<BpxSolid> result = extruder.Make();
    ASSERT_TRUE(result);

    const BpxTpSolid& solid = *result.Value().Data();
    const BpxTpShell& shell = solid.OuterShell();
    ASSERT_EQ(shell.FaceCount(), 4u);

    const BpxTpStorage& resultStorage =
        result.Value().Shape().Rep()->Storage();

    EXPECT_EQ(resultStorage.VertexCount(), 4u);
    EXPECT_EQ(resultStorage.EdgeCount(), 6u);
    EXPECT_EQ(resultStorage.FaceCount(), 4u);

    EXPECT_NE(
        dynamic_cast<const BpxLinearSweepSurface*>(
            &shell.GetFace(0).Surface()),
        nullptr);

    const BpxTpFace& top = shell.GetFace(3);
    const BpxTpEdge& topEdge =
        top.OuterWire().GetCoEdge(0).GetEdge();
    EXPECT_NE(
        dynamic_cast<const BpxTranslatedCurve3d*>(
            &topEdge.Curve()),
        nullptr);

    // 半圆轮廓的两个端盖都应是圆形 pcurve
    for (std::size_t f = 2; f < shell.FaceCount(); ++f)
    {
        const BpxTpFace& cap = shell.GetFace(f);
        ASSERT_TRUE(cap.HasPCurves());

        for (std::size_t i = 0; i < cap.OuterWire().CoEdgeCount(); ++i)
        {
            const BpxTpCoEdge& coEdge =
                cap.OuterWire().GetCoEdge(i);
            ASSERT_TRUE(coEdge.HasPCurve());
            const BpxCircle2d* circle =
                dynamic_cast<const BpxCircle2d*>(coEdge.PCurve());
            ASSERT_NE(circle, nullptr);

            EXPECT_DOUBLE_EQ(circle->Radius(), 10.0);

            const BpxTpEdge& edge = coEdge.GetEdge();
            double u = 0.0;
            double v = 0.0;
            ASSERT_TRUE(cap.Surface().Project(
                edge.Curve().Value(edge.FirstParameter()), u, v));
            const BpxPoint2d value =
                circle->Value(edge.FirstParameter());
            EXPECT_NEAR(value.U(), u, 1e-9);
            EXPECT_NEAR(value.V(), v, 1e-9);
        }
    }
}

TEST(BpxMakeExtrusion, RejectsOpenProfile)
{
    BpxShape openWire = MakeWire({
        BpxPoint3d(0.0, 0.0, 0.0),
        BpxPoint3d(10.0, 0.0, 0.0),
        BpxPoint3d(10.0, 10.0, 0.0),
    }, false);

    EXPECT_THROW(
        BpxMakeExtrusion(
            openWire,
            BpxVector3d(0.0, 0.0, 1.0),
            5.0),
        std::invalid_argument);
}

TEST(BpxMakeExtrusion, RejectsNonPlanarProfile)
{
    BpxShape wire = MakeWire({
        BpxPoint3d(0.0, 0.0, 0.0),
        BpxPoint3d(10.0, 0.0, 0.0),
        BpxPoint3d(10.0, 10.0, 2.0),
        BpxPoint3d(0.0, 10.0, 0.0),
    }, true);

    EXPECT_THROW(
        BpxMakeExtrusion(
            wire,
            BpxVector3d(0.0, 0.0, 1.0),
            5.0),
        std::invalid_argument);
}

TEST(BpxMakeExtrusion, RejectsInvalidSweep)
{
    const BpxShape profile = MakeRectangleWire(0.0, 0.0, 10.0, 10.0);

    EXPECT_THROW(
        BpxMakeExtrusion(
            profile,
            BpxVector3d(0.0, 0.0, 1.0),
            0.0),
        std::invalid_argument);

    EXPECT_THROW(
        BpxMakeExtrusion(
            profile,
            BpxVector3d(0.0, 0.0, 0.0),
            5.0),
        std::invalid_argument);

    EXPECT_THROW(
        BpxMakeExtrusion(
            profile,
            BpxVector3d(1.0, 0.0, 0.0),
            5.0),
        std::invalid_argument);
}

TEST(BpxMakeExtrusion, ExtrudedSolidRoundTripsThroughBPX)
{
    const BpxShape profile = MakeRectangleWire(0.0, 0.0, 10.0, 20.0);
    BpxMakeExtrusion extruder(
        profile, BpxVector3d(0.0, 0.0, 1.0), 5.0);

    const BpxResult<BpxSolid> result = extruder.Make();
    ASSERT_TRUE(result);

    const std::filesystem::path path =
        std::filesystem::temp_directory_path() /
        "librepx_extruder_roundtrip.bpx";

    BpxBPXWriter writer;
    const BpxResult<bool> write =
        writer.WriteFile(path.string(), result.Value().Shape());
    ASSERT_TRUE(write);

    BpxBPXReader reader;
    const BpxResult<BpxShape> read =
        reader.ReadFile(path.string());
    ASSERT_TRUE(read);

    std::remove(path.string().c_str());

    const BpxSolid readSolid(read.Value());
    const BpxTpStorage& storage =
        readSolid.Shape().Rep()->Storage();

    EXPECT_EQ(storage.VertexCount(), 8u);
    EXPECT_EQ(storage.EdgeCount(), 12u);
    EXPECT_EQ(storage.FaceCount(), 6u);

    const BpxTpShell& shell = readSolid->OuterShell();
    EXPECT_NE(
        dynamic_cast<const BpxLinearSweepSurface*>(
            &shell.GetFace(0).Surface()),
        nullptr);

    const BpxTpFace& top = shell.GetFace(shell.FaceCount() - 1);
    const BpxTpEdge& topEdge =
        top.OuterWire().GetCoEdge(0).GetEdge();
    EXPECT_NE(
        dynamic_cast<const BpxTranslatedCurve3d*>(
            &topEdge.Curve()),
        nullptr);
}
