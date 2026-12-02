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

#include "BpxBPXReader.h"
#include "BpxBPXWriter.h"

#include "BpxBezier3d.h"
#include "BpxBezierSurface.h"
#include "BpxCircle2d.h"
#include "BpxCircle3d.h"
#include "BpxCylinderSurface.h"
#include "BpxHandle.h"
#include "BpxLine2d.h"
#include "BpxLine3d.h"
#include "BpxNurbsCurve.h"
#include "BpxNurbsCurve2d.h"
#include "BpxNurbsSurface.h"
#include "BpxPlaneSurface.h"
#include "BpxPoint2d.h"
#include "BpxRevolutionSurface.h"
#include "BpxSphereSurface.h"
#include "BpxTorusSurface.h"
#include "BpxTpCoEdge.h"
#include "BpxTpCompound.h"
#include "BpxTpEdge.h"
#include "BpxTpFace.h"
#include "BpxTpGraph.h"
#include "BpxTpShell.h"
#include "BpxTpSolid.h"
#include "BpxTpStorage.h"
#include "BpxTpVertex.h"
#include "BpxTpWire.h"

#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace
{

std::vector<std::vector<BpxPoint3d>> CubeFaceLoops()
{
    const BpxPoint3d p0(0.0, 0.0, 0.0);
    const BpxPoint3d p1(10.0, 0.0, 0.0);
    const BpxPoint3d p2(10.0, 10.0, 0.0);
    const BpxPoint3d p3(0.0, 10.0, 0.0);
    const BpxPoint3d p4(0.0, 0.0, 10.0);
    const BpxPoint3d p5(10.0, 0.0, 10.0);
    const BpxPoint3d p6(10.0, 10.0, 10.0);
    const BpxPoint3d p7(0.0, 10.0, 10.0);

    return {
        {p0, p3, p2, p1},
        {p4, p5, p6, p7},
        {p0, p1, p5, p4},
        {p3, p7, p6, p2},
        {p0, p4, p7, p3},
        {p1, p2, p6, p5},
    };
}

BpxShape MakeCubeSolid()
{
    BpxShape maker = MakeSolid(CubeFaceLoops());
    return maker;
}

BpxShape RoundTrip(const BpxShape& shape)
{
    BpxBPXWriter writer;
    const BpxResult<std::vector<std::uint8_t>> bytes =
        writer.WriteBytes(shape);

    EXPECT_TRUE(bytes.IsOk()) << writer.Log().ToString();
    if (!bytes.IsOk())
    {
        return BpxShape();
    }

    BpxBPXReader reader;
    const BpxResult<BpxShape> loaded = reader.ReadBytes(bytes.Value());

    EXPECT_TRUE(loaded.IsOk()) << reader.Log().ToString();
    return loaded.IsOk() ? loaded.Value() : BpxShape();
}

const BpxTpStorage& StorageOf(const BpxShape& shape)
{
    return shape.Rep()->Storage();
}

} // namespace

TEST(BpxBPX, EmptyShapeIsRejected)
{
    BpxBPXWriter writer;
    const BpxResult<std::vector<std::uint8_t>> bytes =
        writer.WriteBytes(BpxShape());

    EXPECT_FALSE(bytes.IsOk());
    EXPECT_EQ(bytes.Status(), BpxStatus::EmptyShape);
}

TEST(BpxBPX, SolidRoundTripPreservesTopologyAndGeometry)
{
    const BpxShape cube = MakeCubeSolid();
    ASSERT_EQ(cube.ShapeType(), BpxShapeType::Solid);

    const BpxShape loaded = RoundTrip(cube);
    ASSERT_TRUE(loaded) << "roundtrip failed";
    ASSERT_EQ(loaded.ShapeType(), BpxShapeType::Solid);

    const BpxTpStorage& storage = StorageOf(loaded);
    EXPECT_EQ(storage.VertexCount(), 24u);
    EXPECT_EQ(storage.EdgeCount(), 24u);
    EXPECT_EQ(storage.CoEdgeCount(), 24u);
    EXPECT_EQ(storage.WireCount(), 6u);
    EXPECT_EQ(storage.FaceCount(), 6u);
    EXPECT_EQ(storage.ShellCount(), 1u);
    EXPECT_EQ(storage.SolidCount(), 1u);

    const BpxTpSolid& solid =
        static_cast<const BpxTpSolid&>(*loaded.Get());
    EXPECT_EQ(solid.OuterShell().FaceCount(), 6u);
}

TEST(BpxBPX, ModelToleranceRoundTrip)
{
    BpxHandle<BpxTpGraph> graph =
        BpxMakeHandle<BpxTpGraph>(BpxTolerance{1e-4, 1e-7});
    BpxTpVertex& vertex =
        graph->Storage().CreateVertex(BpxPoint3d(1.0, 2.0, 3.0));
    const BpxShape shape(graph, &vertex);

    const BpxShape loaded = RoundTrip(shape);
    ASSERT_TRUE(loaded);
    ASSERT_EQ(loaded.ShapeType(), BpxShapeType::Vertex);

    const BpxTpVertex& loadedVertex =
        static_cast<const BpxTpVertex&>(*loaded.Get());
    EXPECT_DOUBLE_EQ(loadedVertex.Tolerance().linear, 1e-4);
    EXPECT_DOUBLE_EQ(loadedVertex.Tolerance().angular, 1e-7);
    EXPECT_DOUBLE_EQ(loaded.Rep()->Storage().Tolerance().linear, 1e-4);
    EXPECT_DOUBLE_EQ(loaded.Rep()->Storage().Tolerance().angular, 1e-7);
}

TEST(BpxBPX, ReversedFaceOrientationSurvives)
{
    BpxShape face = MakePlanarFace({
        BpxPoint3d(0.0, 0.0, 0.0),
        BpxPoint3d(10.0, 0.0, 0.0),
        BpxPoint3d(10.0, 10.0, 0.0),
        BpxPoint3d(0.0, 10.0, 0.0),
    });

    static_cast<BpxTpFace*>(face.Get())->Reverse();
    ASSERT_EQ(face.Orientation(), BpxOrientation::Reversed);

    const BpxShape loaded = RoundTrip(face);
    ASSERT_TRUE(loaded);
    EXPECT_EQ(loaded.Orientation(), BpxOrientation::Reversed);
}

TEST(BpxBPX, FaceRootPullsCrossGraphWireIntoFile)
{
    BpxShape wireMaker = MakeWire({
        BpxPoint3d(0.0, 0.0, 0.0),
        BpxPoint3d(10.0, 0.0, 0.0),
        BpxPoint3d(10.0, 10.0, 0.0),
        BpxPoint3d(0.0, 10.0, 0.0),
    }, true);

    BpxShape faceMaker = MakeFace
        (BpxMakeHandle<BpxPlaneSurface>(
            BpxPoint3d(0.0, 0.0, 0.0),
            BpxVector3d(10.0, 0.0, 0.0),
            BpxVector3d(0.0, 10.0, 0.0)),
        wireMaker);

    const BpxShape loaded = RoundTrip(faceMaker);
    ASSERT_TRUE(loaded);
    ASSERT_EQ(loaded.ShapeType(), BpxShapeType::Face);

    const BpxTpFace& face =
        static_cast<const BpxTpFace&>(*loaded.Get());
    EXPECT_EQ(face.OuterWire().CoEdgeCount(), 4u);

    const BpxTpStorage& storage = StorageOf(loaded);
    EXPECT_EQ(storage.VertexCount(), 4u);
    EXPECT_EQ(storage.EdgeCount(), 4u);
    EXPECT_EQ(storage.WireCount(), 1u);
    EXPECT_EQ(storage.FaceCount(), 1u);
}

TEST(BpxBPX, SharedWireIsNotDuplicatedAcrossFaces)
{
    BpxShape wireMaker = MakeWire({
        BpxPoint3d(0.0, 0.0, 0.0),
        BpxPoint3d(10.0, 0.0, 0.0),
        BpxPoint3d(10.0, 10.0, 0.0),
        BpxPoint3d(0.0, 10.0, 0.0),
    }, true);

    const BpxHandle<BpxPlaneSurface> surface =
        BpxMakeHandle<BpxPlaneSurface>(
            BpxPoint3d(0.0, 0.0, 0.0),
            BpxVector3d(10.0, 0.0, 0.0),
            BpxVector3d(0.0, 10.0, 0.0));

    BpxShape first = MakeFace(surface, wireMaker);
    BpxShape second = MakeFace(surface, wireMaker);

    BpxShape compoundMaker = MakeCompound({
        first,
        second,
    });

    const BpxShape loaded = RoundTrip(compoundMaker);
    ASSERT_TRUE(loaded);
    ASSERT_EQ(loaded.ShapeType(), BpxShapeType::Compound);

    const BpxTpCompound& compound =
        static_cast<const BpxTpCompound&>(*loaded.Get());
    ASSERT_EQ(compound.ShapeCount(), 2u);

    const BpxTpFace& face0 =
        static_cast<const BpxTpFace&>(compound.GetShape(0));
    const BpxTpFace& face1 =
        static_cast<const BpxTpFace&>(compound.GetShape(1));

    EXPECT_EQ(&face0.OuterWire(), &face1.OuterWire());
    EXPECT_EQ(&face0.Surface(), &face1.Surface());
    EXPECT_EQ(StorageOf(loaded).WireCount(), 1u);
}

TEST(BpxBPX, NurbsCurveRoundTrip)
{
    const BpxHandle<BpxNurbsCurve> curve =
        BpxMakeHandle<BpxNurbsCurve>(
            std::vector<BpxPoint3d>{
                BpxPoint3d(0.0, 0.0, 0.0),
                BpxPoint3d(5.0, 10.0, 0.0),
                BpxPoint3d(10.0, -5.0, 0.0),
                BpxPoint3d(15.0, 0.0, 0.0),
            },
            std::vector<double>{1.0, 1.0, 1.0, 1.0},
            std::vector<double>{0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0},
            3);

    BpxShape start = MakeVertex(BpxPoint3d(0.0, 0.0, 0.0));
    BpxShape end = MakeVertex(BpxPoint3d(15.0, 0.0, 0.0));

    BpxShape edgeMaker = MakeEdge(
        start, end, *curve, 0.0, 1.0);

    BpxShape wireMaker = MakeWire({edgeMaker}, false);

    const BpxShape loaded = RoundTrip(wireMaker);
    ASSERT_TRUE(loaded);
    ASSERT_EQ(loaded.ShapeType(), BpxShapeType::Wire);

    const BpxTpWire& wire =
        static_cast<const BpxTpWire&>(*loaded.Get());
    ASSERT_EQ(wire.CoEdgeCount(), 1u);

    const BpxNurbsCurve* readCurve = dynamic_cast<const BpxNurbsCurve*>(
        &wire.GetCoEdge(0).GetEdge().Curve());
    ASSERT_NE(readCurve, nullptr);
    EXPECT_EQ(readCurve->Degree(), 3u);
    EXPECT_EQ(readCurve->ControlPointCount(), 4u);
    EXPECT_DOUBLE_EQ(readCurve->ControlPoints()[1].Y(), 10.0);
    EXPECT_DOUBLE_EQ(readCurve->Weights()[2], 1.0);
}

TEST(BpxBPX, NurbsSurfaceRoundTrip)
{
    const BpxHandle<BpxNurbsSurface> surface =
        BpxMakeHandle<BpxNurbsSurface>(
            std::vector<std::vector<BpxPoint3d>>{
                {BpxPoint3d(0.0, 0.0, 0.0), BpxPoint3d(10.0, 0.0, 0.0)},
                {BpxPoint3d(0.0, 10.0, 5.0), BpxPoint3d(10.0, 10.0, 5.0)},
            },
            std::vector<std::vector<double>>{
                {1.0, 1.0},
                {1.0, 1.0},
            },
            std::vector<double>{0.0, 0.0, 1.0, 1.0},
            std::vector<double>{0.0, 0.0, 1.0, 1.0},
            1,
            1);

    BpxShape wireMaker = MakeWire({
        BpxPoint3d(0.0, 0.0, 0.0),
        BpxPoint3d(10.0, 0.0, 0.0),
        BpxPoint3d(10.0, 10.0, 0.0),
        BpxPoint3d(0.0, 10.0, 0.0),
    }, true);

    BpxShape faceMaker = MakeFace(surface, wireMaker);
    const BpxShape loaded = RoundTrip(faceMaker);
    ASSERT_TRUE(loaded);
    ASSERT_EQ(loaded.ShapeType(), BpxShapeType::Face);

    const BpxTpFace& face =
        static_cast<const BpxTpFace&>(*loaded.Get());
    const BpxNurbsSurface* readSurface =
        dynamic_cast<const BpxNurbsSurface*>(&face.Surface());
    ASSERT_NE(readSurface, nullptr);
    EXPECT_EQ(readSurface->RowCount(), 2u);
    EXPECT_EQ(readSurface->ColumnCount(), 2u);
    EXPECT_DOUBLE_EQ(readSurface->Value(1.0, 1.0).Z(), 5.0);
}

TEST(BpxBPX, RevolutionSurfaceRoundTrip)
{
    BpxLine3d profile(
        BpxPoint3d(10.0, 0.0, 0.0),
        BpxVector3d(0.0, 0.0, 1.0));
    const BpxHandle<BpxRevolutionSurface> surface =
        BpxMakeHandle<BpxRevolutionSurface>(
            profile,
            BpxPoint3d(0.0, 0.0, 0.0),
            BpxVector3d(0.0, 0.0, 1.0));

    BpxShape wireMaker = MakeWire({
        BpxPoint3d(10.0, 0.0, 0.0),
        BpxPoint3d(0.0, 10.0, 0.0),
        BpxPoint3d(-10.0, 0.0, 0.0),
        BpxPoint3d(0.0, -10.0, 0.0),
    }, true);

    BpxShape faceMaker = MakeFace(surface, wireMaker);
    const BpxShape loaded = RoundTrip(faceMaker);
    ASSERT_TRUE(loaded);

    const BpxTpFace& face =
        static_cast<const BpxTpFace&>(*loaded.Get());
    const BpxRevolutionSurface* readSurface =
        dynamic_cast<const BpxRevolutionSurface*>(&face.Surface());
    ASSERT_NE(readSurface, nullptr);
    EXPECT_DOUBLE_EQ(readSurface->Profile().Value(0.0).X(), 10.0);
    EXPECT_DOUBLE_EQ(readSurface->AxisOrigin().Z(), 0.0);
}

TEST(BpxBPX, CircleAndBezierCurvesRoundTrip)
{
    BpxCircle3d circle(
        BpxPoint3d(0.0, 0.0, 0.0),
        BpxVector3d(0.0, 0.0, 1.0),
        BpxVector3d(1.0, 0.0, 0.0),
        10.0);
    BpxShape circleEdge = MakeCurveEdge(circle, 0.0, 6.283185307179586);

    BpxBezier3d bezier(std::vector<BpxPoint3d>{
        BpxPoint3d(0.0, 0.0, 0.0),
        BpxPoint3d(5.0, 10.0, 0.0),
        BpxPoint3d(10.0, 0.0, 0.0),
    });
    BpxShape bezierEdge = MakeCurveEdge(bezier, 0.0, 1.0);

    BpxShape compoundMaker = MakeCompound({
        circleEdge,
        bezierEdge,
    });

    const BpxShape loaded = RoundTrip(compoundMaker);
    ASSERT_TRUE(loaded);
    ASSERT_EQ(loaded.ShapeType(), BpxShapeType::Compound);

    const BpxTpCompound& compound =
        static_cast<const BpxTpCompound&>(*loaded.Get());
    ASSERT_EQ(compound.ShapeCount(), 2u);

    const BpxTpEdge& readCircleEdge =
        static_cast<const BpxTpEdge&>(compound.GetShape(0));
    const BpxCircle3d* readCircle = dynamic_cast<const BpxCircle3d*>(
        &readCircleEdge.Curve());
    ASSERT_NE(readCircle, nullptr);
    EXPECT_DOUBLE_EQ(readCircle->Radius(), 10.0);

    const BpxTpEdge& readBezierEdge =
        static_cast<const BpxTpEdge&>(compound.GetShape(1));
    const BpxBezier3d* readBezier = dynamic_cast<const BpxBezier3d*>(
        &readBezierEdge.Curve());
    ASSERT_NE(readBezier, nullptr);
    EXPECT_EQ(readBezier->ControlPointCount(), 3u);
    EXPECT_DOUBLE_EQ(readBezier->ControlPoints()[1].Y(), 10.0);
}

TEST(BpxBPX, AnalyticAndBezierSurfacesRoundTrip)
{
    BpxShape wireMaker = MakeWire({
        BpxPoint3d(0.0, 0.0, 0.0),
        BpxPoint3d(10.0, 0.0, 0.0),
        BpxPoint3d(10.0, 10.0, 0.0),
        BpxPoint3d(0.0, 10.0, 0.0),
    }, true);

    BpxShape cylinderFace = MakeFace
        (BpxMakeHandle<BpxCylinderSurface>(
            BpxPoint3d(0.0, 0.0, 0.0),
            BpxVector3d(0.0, 0.0, 1.0),
            5.0),
        wireMaker);
    BpxShape sphereFace = MakeFace
        (BpxMakeHandle<BpxSphereSurface>(
            BpxPoint3d(0.0, 0.0, 0.0), 5.0),
        wireMaker);
    BpxShape torusFace = MakeFace
        (BpxMakeHandle<BpxTorusSurface>(
            BpxPoint3d(0.0, 0.0, 0.0),
            BpxVector3d(0.0, 0.0, 1.0),
            10.0,
            2.0),
        wireMaker);
    BpxShape bezierFace = MakeFace
        (BpxMakeHandle<BpxBezierSurface>(
            std::vector<std::vector<BpxPoint3d>>{
                {BpxPoint3d(0.0, 0.0, 0.0), BpxPoint3d(10.0, 0.0, 0.0)},
                {BpxPoint3d(0.0, 10.0, 0.0), BpxPoint3d(10.0, 10.0, 4.0)},
            }),
        wireMaker);

    BpxShape compoundMaker = MakeCompound({
        cylinderFace,
        sphereFace,
        torusFace,
        bezierFace,
    });

    const BpxShape loaded = RoundTrip(compoundMaker);
    ASSERT_TRUE(loaded);
    ASSERT_EQ(loaded.ShapeType(), BpxShapeType::Compound);

    const BpxTpCompound& compound =
        static_cast<const BpxTpCompound&>(*loaded.Get());
    ASSERT_EQ(compound.ShapeCount(), 4u);

    const BpxTpFace& cylinder =
        static_cast<const BpxTpFace&>(compound.GetShape(0));
    const BpxTpFace& sphere =
        static_cast<const BpxTpFace&>(compound.GetShape(1));
    const BpxTpFace& torus =
        static_cast<const BpxTpFace&>(compound.GetShape(2));
    const BpxTpFace& bezier =
        static_cast<const BpxTpFace&>(compound.GetShape(3));

    const BpxCylinderSurface* readCylinder =
        dynamic_cast<const BpxCylinderSurface*>(&cylinder.Surface());
    const BpxSphereSurface* readSphere =
        dynamic_cast<const BpxSphereSurface*>(&sphere.Surface());
    const BpxTorusSurface* readTorus =
        dynamic_cast<const BpxTorusSurface*>(&torus.Surface());
    const BpxBezierSurface* readBezier =
        dynamic_cast<const BpxBezierSurface*>(&bezier.Surface());

    ASSERT_NE(readCylinder, nullptr);
    ASSERT_NE(readSphere, nullptr);
    ASSERT_NE(readTorus, nullptr);
    ASSERT_NE(readBezier, nullptr);
    EXPECT_DOUBLE_EQ(readCylinder->Radius(), 5.0);
    EXPECT_DOUBLE_EQ(readSphere->Radius(), 5.0);
    EXPECT_DOUBLE_EQ(readTorus->MajorRadius(), 10.0);
    EXPECT_DOUBLE_EQ(readTorus->MinorRadius(), 2.0);
    EXPECT_DOUBLE_EQ(readBezier->ControlNet()[1][1].Z(), 4.0);
}

TEST(BpxBPX, WriteAndReadFile)
{
    const BpxShape cube = MakeCubeSolid();
    const std::filesystem::path path =
        std::filesystem::temp_directory_path() /
        "librepx_bpx_roundtrip.bpx";

    BpxBPXWriter writer;
    const BpxResult<bool> saved = writer.WriteFile(path.string(), cube);
    ASSERT_TRUE(saved.IsOk()) << writer.Log().ToString();

    BpxBPXReader reader;
    const BpxResult<BpxShape> loaded = reader.ReadFile(path.string());
    ASSERT_TRUE(loaded.IsOk()) << reader.Log().ToString();
    EXPECT_EQ(loaded.Value().ShapeType(), BpxShapeType::Solid);

    std::filesystem::remove(path);
}

// pcurve 往返：v3 CoEdge 内联 pcurve，line 与 circle 都要保住参数值
TEST(BpxBPX, PCurveRoundTrip)
{
    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();
    BpxTpStorage& storage = graph->Storage();

    BpxTpVertex& v0 = storage.CreateVertex(BpxPoint3d(0.0, 0.0, 0.0));
    BpxTpVertex& v1 = storage.CreateVertex(BpxPoint3d(10.0, 0.0, 0.0));
    BpxTpVertex& v2 = storage.CreateVertex(BpxPoint3d(10.0, 10.0, 0.0));
    BpxTpVertex& v3 = storage.CreateVertex(BpxPoint3d(0.0, 10.0, 0.0));

    auto makeEdge = [&](BpxTpVertex& a, BpxTpVertex& b)
    {
        const BpxVector3d direction(b.Point().X() - a.Point().X(),
                                   b.Point().Y() - a.Point().Y(),
                                   b.Point().Z() - a.Point().Z());
        BpxTpEdge& edge = storage.CreateEdge(
            BpxMakeHandle<BpxLine3d>(a.Point(), direction),
            BpxHandle<BpxTpVertex>(&a),
            BpxHandle<BpxTpVertex>(&b),
            0.0,
            1.0,
            BpxOrientation::Forward,
            1e-7);
        return BpxHandle<BpxTpEdge>(&edge);
    };

    const BpxHandle<BpxTpEdge> e0 = makeEdge(v0, v1);
    const BpxHandle<BpxTpEdge> e1 = makeEdge(v1, v2);
    const BpxHandle<BpxTpEdge> e2 = makeEdge(v2, v3);
    const BpxHandle<BpxTpEdge> e3 = makeEdge(v3, v0);

    BpxTpWire& wire = storage.CreateWire();

    BpxHandle<BpxCurve2d> p0 = BpxMakeHandle<BpxLine2d>(
        BpxPoint2d(0.0, 0.0), 10.0, 0.0);
    BpxHandle<BpxCurve2d> p1 = BpxMakeHandle<BpxLine2d>(
        BpxPoint2d(10.0, 0.0), 0.0, 10.0);
    BpxHandle<BpxCurve2d> p2 = BpxMakeHandle<BpxCircle2d>(
        BpxPoint2d(5.0, 5.0), 2.5, 0.75, true);
    BpxHandle<BpxCurve2d> p3 = BpxMakeHandle<BpxNurbsCurve2d>(
        std::vector<BpxPoint2d>{
            BpxPoint2d(0.0, 10.0), BpxPoint2d(0.0, 0.0)},
        std::vector<double>{1.0, 1.0},
        std::vector<double>{0.0, 0.0, 1.0, 1.0},
        1);

    BpxTpCoEdge& c0 = storage.CreateCoEdge(
        e0, BpxOrientation::Forward, std::move(p0));
    BpxTpCoEdge& c1 = storage.CreateCoEdge(
        e1, BpxOrientation::Forward, std::move(p1));
    BpxTpCoEdge& c2 = storage.CreateCoEdge(
        e2, BpxOrientation::Forward, std::move(p2));
    BpxTpCoEdge& c3 = storage.CreateCoEdge(
        e3, BpxOrientation::Forward, std::move(p3));

    storage.AddCoEdge(wire, c0);
    storage.AddCoEdge(wire, c1);
    storage.AddCoEdge(wire, c2);
    storage.AddCoEdge(wire, c3);

    BpxTpFace& face = storage.CreateFace(
        BpxMakeHandle<BpxPlaneSurface>(
            BpxPoint3d(0.0, 0.0, 0.0),
            BpxVector3d(1.0, 0.0, 0.0),
            BpxVector3d(0.0, 1.0, 0.0)),
        wire,
        FaceOrientation::Forward);

    const BpxShape shape(graph, &face);
    const BpxShape loaded = RoundTrip(shape);

    ASSERT_TRUE(loaded);
    ASSERT_EQ(loaded.ShapeType(), BpxShapeType::Face);

    const BpxTpFace& loadedFace =
        static_cast<const BpxTpFace&>(*loaded.Get());
    ASSERT_EQ(loadedFace.OuterWire().CoEdgeCount(), 4u);
    EXPECT_TRUE(loadedFace.HasPCurves());

    const BpxTpCoEdge& first = loadedFace.OuterWire().GetCoEdge(0);
    ASSERT_TRUE(first.HasPCurve());
    const BpxLine2d* firstLine =
        dynamic_cast<const BpxLine2d*>(first.PCurve());
    ASSERT_NE(firstLine, nullptr);
    EXPECT_DOUBLE_EQ(firstLine->Origin().U(), 0.0);
    EXPECT_DOUBLE_EQ(firstLine->Origin().V(), 0.0);
    EXPECT_DOUBLE_EQ(firstLine->DU(), 10.0);
    EXPECT_DOUBLE_EQ(firstLine->DV(), 0.0);

    const BpxTpCoEdge& third = loadedFace.OuterWire().GetCoEdge(2);
    ASSERT_TRUE(third.HasPCurve());
    const BpxCircle2d* thirdCircle =
        dynamic_cast<const BpxCircle2d*>(third.PCurve());
    ASSERT_NE(thirdCircle, nullptr);
    EXPECT_DOUBLE_EQ(thirdCircle->Center().U(), 5.0);
    EXPECT_DOUBLE_EQ(thirdCircle->Center().V(), 5.0);
    EXPECT_DOUBLE_EQ(thirdCircle->Radius(), 2.5);
    EXPECT_DOUBLE_EQ(thirdCircle->ReferenceAngle(), 0.75);
    EXPECT_TRUE(thirdCircle->IsClockwise());

    const BpxTpCoEdge& fourth =
        loadedFace.OuterWire().GetCoEdge(3);
    ASSERT_TRUE(fourth.HasPCurve());
    const BpxNurbsCurve2d* fourthNurbs =
        dynamic_cast<const BpxNurbsCurve2d*>(fourth.PCurve());
    ASSERT_NE(fourthNurbs, nullptr);
    EXPECT_EQ(fourthNurbs->Degree(), 1u);
    EXPECT_EQ(fourthNurbs->ControlPointCount(), 2u);
    EXPECT_DOUBLE_EQ(fourthNurbs->Value(0.0).U(), 0.0);
    EXPECT_DOUBLE_EQ(fourthNurbs->Value(0.0).V(), 10.0);
    EXPECT_DOUBLE_EQ(fourthNurbs->Value(0.5).V(), 5.0);
    EXPECT_DOUBLE_EQ(fourthNurbs->Value(1.0).V(), 0.0);
}

TEST(BpxBPX, CorruptFileIsRejected)
{
    const BpxShape cube = MakeCubeSolid();

    BpxBPXWriter writer;
    const BpxResult<std::vector<std::uint8_t>> bytes =
        writer.WriteBytes(cube);
    ASSERT_TRUE(bytes.IsOk()) << writer.Log().ToString();

    std::vector<std::uint8_t> badMagic = bytes.Value();
    badMagic[0] = static_cast<std::uint8_t>('X');

    BpxBPXReader reader;
    EXPECT_FALSE(reader.ReadBytes(badMagic).IsOk());

    std::vector<std::uint8_t> badChecksum = bytes.Value();
    badChecksum.back() ^= 0x5Au;

    BpxBPXReader checksumReader;
    const BpxResult<BpxShape> loaded =
        checksumReader.ReadBytes(badChecksum);
    EXPECT_FALSE(loaded.IsOk());
    EXPECT_EQ(loaded.Status(), BpxStatus::InvalidInput);
    EXPECT_TRUE(checksumReader.Log().HasErrors());
}
