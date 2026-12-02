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

#include "BpxSTEPParser.h"
#include "BpxSTEPReader.h"
#include "BpxSTEPSchema.h"
#include "BpxSTEPWriter.h"
#include "BpxTypedShape.h"
#include "BpxCylinderSurface.h"
#include "BpxMakeExtrusion.h"
#include "BpxHandle.h"
#include "BpxLine2d.h"
#include "BpxLine3d.h"
#include "BpxNurbsCurve.h"
#include "BpxNurbsCurve2d.h"
#include "BpxNurbsSurface.h"
#include "BpxPlaneSurface.h"
#include "BpxSphereSurface.h"
#include "BpxTorusSurface.h"
#include "BpxTpFace.h"
#include "BpxTpStorage.h"
#include "BpxTpVertex.h"

#include <algorithm>
#include <filesystem>
#include <fstream>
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
        {p0, p3, p2, p1}, // bottom
        {p4, p5, p6, p7}, // top
        {p0, p1, p5, p4}, // front
        {p3, p7, p6, p2}, // back
        {p0, p4, p7, p3}, // left
        {p1, p2, p6, p5}, // right
    };
}

BpxShape MakeCubeSolid()
{
    BpxShape maker = MakeSolid(CubeFaceLoops());
    return maker;
}
}  // namespace

TEST(BpxSTEP, ParserReadsSchemaAndHeader)
{
    const std::string text =
        "ISO-10303-21;\n"
        "HEADER;\n"
        "FILE_DESCRIPTION(('test'),'2;1');\n"
        "FILE_NAME('box.step','2026-11-22T00:00:00',(''),(''),'','','');\n"
        "FILE_SCHEMA(('CONFIG_CONTROL_DESIGN { 1 0 10303 203 1 1 1 1 }'));\n"
        "ENDSEC;\n"
        "DATA;\n"
        "#1=CARTESIAN_POINT('',(0.,0.,0.));\n"
        "ENDSEC;\n"
        "END-ISO-10303-21;\n";

    BpxSTEPParser parser(text);
    BpxSTEPContext context = parser.Parse();

    EXPECT_EQ(BpxSTEPSchema::Normalize(context.Schema()), "AP203");
    EXPECT_EQ(context.FileName(), "box.step");
    ASSERT_TRUE(context.HasEntity(1));
    EXPECT_EQ(context.FindEntity(1)->TypeName(), "CARTESIAN_POINT");
}

TEST(BpxSTEP, WriterEmitsPart21Structure)
{
    BpxSTEPWriterOptions options;
    options.Schema = "AP203";
    options.ProductName = "unit-cube";
    BpxSTEPWriter writer(options);

    BpxResult<std::string> text = writer.WriteString(MakeCubeSolid());
    ASSERT_TRUE(text.IsOk()) << writer.Log().ToString();
    const std::string& output = text.Value();

    EXPECT_NE(output.find("ISO-10303-21;"), std::string::npos);
    EXPECT_NE(output.find("FILE_SCHEMA(('CONFIG_CONTROL_DESIGN"), std::string::npos);
    EXPECT_NE(output.find("MANIFOLD_SOLID_BREP"), std::string::npos);
    EXPECT_NE(output.find("CARTESIAN_POINT"), std::string::npos);
    EXPECT_NE(output.find("EDGE_CURVE"), std::string::npos);
    EXPECT_NE(output.find("ADVANCED_FACE"), std::string::npos);
    EXPECT_NE(output.find("ADVANCED_BREP_SHAPE_REPRESENTATION"), std::string::npos);
    EXPECT_NE(output.find("unit-cube"), std::string::npos);
}

TEST(BpxSTEP, WriterEmitsAp214SchemaByDefault)
{
    BpxSTEPWriter writer;
    BpxResult<std::string> text = writer.WriteString(MakeCubeSolid());
    ASSERT_TRUE(text.IsOk()) << writer.Log().ToString();
    EXPECT_NE(text.Value().find("FILE_SCHEMA(('AUTOMOTIVE_DESIGN"),
              std::string::npos);
}

TEST(BpxSTEP, CubeSolidRoundTrip)
{
    const BpxShape source = MakeCubeSolid();
    ASSERT_EQ(source.ShapeType(), BpxShapeType::Solid);

    BpxSTEPWriter writer;
    BpxResult<std::string> text = writer.WriteString(source);
    ASSERT_TRUE(text.IsOk()) << writer.Log().ToString();

    BpxSTEPReader reader;
    BpxResult<BpxShape> read = reader.ReadString(text.Value());
    ASSERT_TRUE(read.IsOk()) << reader.Log().ToString();

    BpxShape shape = read.Value();
    ASSERT_EQ(shape.ShapeType(), BpxShapeType::Solid);

    BpxSolid solid(shape);
    ASSERT_EQ(solid->OuterShell().FaceCount(), 6u);
    for (std::size_t index = 0; index < solid->OuterShell().FaceCount(); ++index)
    {
        EXPECT_EQ(solid->OuterShell().GetFace(index).OuterWire().CoEdgeCount(), 4u);
    }
}

TEST(BpxSTEP, SurfaceCurvePCurveIsMappedToCoEdge)
{
    const std::string text =
        "ISO-10303-21;\n"
        "HEADER;\n"
        "FILE_DESCRIPTION((''),'2;1');\n"
        "FILE_NAME('pcurve.step','2026-11-22T00:00:00',(''),(''),'','','');\n"
        "FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\n"
        "ENDSEC;\n"
        "DATA;\n"
        "#10=CARTESIAN_POINT('',(0.,0.,0.));\n"
        "#11=DIRECTION('',(0.,0.,1.));\n"
        "#12=DIRECTION('',(1.,0.,0.));\n"
        "#13=AXIS2_PLACEMENT_3D('',#10,#11,#12);\n"
        "#14=PLANE('',#13);\n"
        "#20=CARTESIAN_POINT('',(0.,0.,0.));\n"
        "#21=CARTESIAN_POINT('',(10.,0.,0.));\n"
        "#22=CARTESIAN_POINT('',(10.,10.,0.));\n"
        "#23=CARTESIAN_POINT('',(0.,10.,0.));\n"
        "#30=VERTEX_POINT('',#20);\n"
        "#31=VERTEX_POINT('',#21);\n"
        "#32=VERTEX_POINT('',#22);\n"
        "#33=VERTEX_POINT('',#23);\n"
        "#40=DIRECTION('',(1.,0.,0.));\n"
        "#41=VECTOR('',#40,10.);\n"
        "#42=LINE('',#20,#41);\n"
        "#43=DIRECTION('',(0.,1.,0.));\n"
        "#44=VECTOR('',#43,10.);\n"
        "#45=LINE('',#21,#44);\n"
        "#46=DIRECTION('',(-1.,0.,0.));\n"
        "#47=VECTOR('',#46,10.);\n"
        "#48=LINE('',#22,#47);\n"
        "#49=DIRECTION('',(0.,-1.,0.));\n"
        "#50=VECTOR('',#49,10.);\n"
        "#51=LINE('',#23,#50);\n"
        "#60=CARTESIAN_POINT('',(0.,0.));\n"
        "#61=DIRECTION('',(1.,0.));\n"
        "#62=VECTOR('',#61,10.);\n"
        "#63=LINE('',#60,#62);\n"
        "#64=DEFINITIONAL_REPRESENTATION('',(#63),#65);\n"
        "#65=GEOMETRIC_REPRESENTATION_CONTEXT(2);\n"
        "#66=PCURVE('',#63,#64);\n"
        "#67=SURFACE_CURVE('',#42,(#66),.PCURVE_S1.);\n"
        "#90=CARTESIAN_POINT('',(10.,0.));\n"
        "#91=CARTESIAN_POINT('',(10.,10.));\n"
        "#92=B_SPLINE_CURVE_WITH_KNOTS('',1,(#90,#91),.UNSPECIFIED.,.F.,.F.,(2,2),(0.,1.),.UNSPECIFIED.);\n"
        "#93=PCURVE('',#92,#64);\n"
        "#94=SURFACE_CURVE('',#45,(#93),.PCURVE_S1.);\n"
        "#70=EDGE_CURVE('',#30,#31,#67,.T.);\n"
        "#71=EDGE_CURVE('',#31,#32,#94,.T.);\n"
        "#72=EDGE_CURVE('',#32,#33,#48,.T.);\n"
        "#73=EDGE_CURVE('',#33,#30,#51,.T.);\n"
        "#80=ORIENTED_EDGE('',*,*,#70,.T.);\n"
        "#81=ORIENTED_EDGE('',*,*,#71,.T.);\n"
        "#82=ORIENTED_EDGE('',*,*,#72,.T.);\n"
        "#83=ORIENTED_EDGE('',*,*,#73,.T.);\n"
        "#84=EDGE_LOOP('',(#80,#81,#82,#83));\n"
        "#85=FACE_OUTER_BOUND('',#84,.T.);\n"
        "#86=ADVANCED_FACE('',(#85),#14,.T.);\n"
        "ENDSEC;\n"
        "END-ISO-10303-21;\n";

    BpxSTEPReader reader;
    BpxResult<BpxShape> read = reader.ReadString(text);
    ASSERT_TRUE(read.IsOk()) << reader.Log().ToString();

    BpxShape shape = read.Value();
    ASSERT_EQ(shape.ShapeType(), BpxShapeType::Face);
    BpxFace face(shape);
    ASSERT_TRUE(face);

    const BpxTpCoEdge& first =
        face->OuterWire().GetCoEdge(0);
    ASSERT_TRUE(first.HasPCurve());

    const BpxLine2d* line =
        dynamic_cast<const BpxLine2d*>(first.PCurve());
    ASSERT_NE(line, nullptr);
    EXPECT_DOUBLE_EQ(line->Origin().U(), 0.0);
    EXPECT_DOUBLE_EQ(line->Origin().V(), 0.0);
    EXPECT_DOUBLE_EQ(line->DU(), 10.0);
    EXPECT_DOUBLE_EQ(line->DV(), 0.0);

    const BpxTpCoEdge& second =
        face->OuterWire().GetCoEdge(1);
    ASSERT_TRUE(second.HasPCurve());
    const BpxNurbsCurve2d* nurbs =
        dynamic_cast<const BpxNurbsCurve2d*>(second.PCurve());
    ASSERT_NE(nurbs, nullptr);
    EXPECT_DOUBLE_EQ(nurbs->Value(0.0).U(), 10.0);
    EXPECT_DOUBLE_EQ(nurbs->Value(0.0).V(), 0.0);
    EXPECT_DOUBLE_EQ(nurbs->Value(0.5).U(), 10.0);
    EXPECT_DOUBLE_EQ(nurbs->Value(0.5).V(), 5.0);
    EXPECT_DOUBLE_EQ(nurbs->Value(1.0).V(), 10.0);
}

TEST(BpxSTEP, FileRoundTrip){
    const BpxShape source = MakeCubeSolid();
    const std::filesystem::path path =
        std::filesystem::temp_directory_path() / "librepx_step_roundtrip.step";

    BpxSTEPWriter writer;
    BpxResult<bool> written = writer.WriteFile(path.string(), source);
    ASSERT_TRUE(written.IsOk()) << writer.Log().ToString();
    ASSERT_TRUE(std::filesystem::exists(path));

    BpxSTEPReader reader;
    BpxResult<BpxShape> read = reader.ReadFile(path.string());
    ASSERT_TRUE(read.IsOk()) << reader.Log().ToString();
    EXPECT_EQ(read.Value().ShapeType(), BpxShapeType::Solid);

    std::filesystem::remove(path);
}

namespace
{
double MaxVertexX(const BpxShape& shape)
{
    double maximum = 0.0;
    if (shape.Rep() == nullptr)
    {
        return maximum;
    }
    for (const auto& pair : shape.Rep()->Storage().Vertices())
    {
        maximum = std::max(maximum, pair.second->Point().X());
    }
    return maximum;
}
}  // namespace

TEST(BpxSTEP, ReadsMetreUnitsAndScalesToMillimetres)
{
    BpxSTEPWriter writer;
    BpxResult<std::string> text = writer.WriteString(MakeCubeSolid());
    ASSERT_TRUE(text.IsOk()) << writer.Log().ToString();

    std::string metreText = text.Value();
    const std::string milli = "SI_UNIT(.MILLI.,.METRE.)";
    const std::string metre = "SI_UNIT($,.METRE.)";
    const std::size_t position = metreText.find(milli);
    ASSERT_NE(position, std::string::npos);
    metreText.replace(position, milli.size(), metre);

    BpxSTEPReader reader;
    BpxResult<BpxShape> read = reader.ReadString(metreText);
    ASSERT_TRUE(read.IsOk()) << reader.Log().ToString();
    EXPECT_NEAR(MaxVertexX(read.Value()), 10000.0, 1e-6);
}

TEST(BpxSTEP, UnitScaleOverrideWinsOverFileUnits)
{
    BpxSTEPWriter writer;
    BpxResult<std::string> text = writer.WriteString(MakeCubeSolid());
    ASSERT_TRUE(text.IsOk()) << writer.Log().ToString();

    BpxSTEPReaderOptions options;
    options.UnitScaleOverride = 0.5;
    BpxSTEPReader reader(options);
    BpxResult<BpxShape> read = reader.ReadString(text.Value());
    ASSERT_TRUE(read.IsOk()) << reader.Log().ToString();
    EXPECT_NEAR(MaxVertexX(read.Value()), 5.0, 1e-6);
}

TEST(BpxSTEP, ShellRoundTrip)
{
    BpxShape maker = MakeShell(CubeFaceLoops());
    BpxShape source = maker;
    ASSERT_EQ(source.ShapeType(), BpxShapeType::Shell);

    BpxSTEPWriter writer;
    BpxResult<std::string> text = writer.WriteString(source);
    ASSERT_TRUE(text.IsOk()) << writer.Log().ToString();

    BpxSTEPReader reader;
    BpxResult<BpxShape> read = reader.ReadString(text.Value());
    ASSERT_TRUE(read.IsOk()) << reader.Log().ToString();
    ASSERT_EQ(read.Value().ShapeType(), BpxShapeType::Shell);
    EXPECT_EQ(BpxShell(read.Value())->FaceCount(), 6u);
}

namespace
{
BpxShape MakeSquareWire(const BpxPoint3d& p0,
                        const BpxPoint3d& p1,
                        const BpxPoint3d& p2,
                        const BpxPoint3d& p3)
{
    BpxShape v0 = MakeVertex(p0);
    BpxShape v1 = MakeVertex(p1);
    BpxShape v2 = MakeVertex(p2);
    BpxShape v3 = MakeVertex(p3);
    BpxShape e01 = MakeEdge(v0, v1,
                     BpxLine3d(p0, BpxVector3d(p1.X() - p0.X(),
                                                p1.Y() - p0.Y(),
                                                p1.Z() - p0.Z())), 0.0, 1.0);
    BpxShape e12 = MakeEdge(v1, v2,
                     BpxLine3d(p1, BpxVector3d(p2.X() - p1.X(),
                                                p2.Y() - p1.Y(),
                                                p2.Z() - p1.Z())), 0.0, 1.0);
    BpxShape e23 = MakeEdge(v2, v3,
                     BpxLine3d(p2, BpxVector3d(p3.X() - p2.X(),
                                                p3.Y() - p2.Y(),
                                                p3.Z() - p2.Z())), 0.0, 1.0);
    BpxShape e30 = MakeEdge(v3, v0,
                     BpxLine3d(p3, BpxVector3d(p0.X() - p3.X(),
                                                p0.Y() - p3.Y(),
                                                p0.Z() - p3.Z())), 0.0, 1.0);
    BpxShape wire = MakeWire({e01, e12, e23, e30}, true);
    return wire;
}

TEST(BpxSTEP, WriterEmitsPcurvesForExtrudedSolid)
{
    const BpxShape profile = MakeSquareWire(
        BpxPoint3d(0.0, 0.0, 0.0),
        BpxPoint3d(10.0, 0.0, 0.0),
        BpxPoint3d(10.0, 20.0, 0.0),
        BpxPoint3d(0.0, 20.0, 0.0));
    BpxMakeExtrusion extruder(profile, BpxVector3d(0.0, 0.0, 1.0), 5.0);
    const BpxResult<BpxSolid> solidResult = extruder.Make();
    ASSERT_TRUE(solidResult.IsOk());

    BpxSTEPWriter writer;
    BpxResult<std::string> text = writer.WriteString(solidResult.Value().Shape());
    ASSERT_TRUE(text.IsOk()) << writer.Log().ToString();
    EXPECT_NE(text.Value().find("SURFACE_CURVE"), std::string::npos);
    EXPECT_NE(text.Value().find("PCURVE("), std::string::npos);
    std::size_t surfaceCurveCount = 0;
    std::size_t pcurveEntityCount = 0;
    for (std::size_t position = text.Value().find("SURFACE_CURVE");
         position != std::string::npos;
         position = text.Value().find("SURFACE_CURVE", position + 1))
    {
        ++surfaceCurveCount;
    }
    for (std::size_t position = text.Value().find("PCURVE(");
         position != std::string::npos;
         position = text.Value().find("PCURVE(", position + 1))
    {
        ++pcurveEntityCount;
    }
    EXPECT_EQ(surfaceCurveCount, 12u);
    EXPECT_EQ(pcurveEntityCount, 24u);

    BpxSTEPReader reader;
    BpxResult<BpxShape> read = reader.ReadString(text.Value());
    ASSERT_TRUE(read.IsOk()) << reader.Log().ToString();
    ASSERT_EQ(read.Value().ShapeType(), BpxShapeType::Solid);

    const BpxTpSolid& solid = *BpxSolid(read.Value());
    const BpxTpShell& shell = solid.OuterShell();
    ASSERT_EQ(shell.FaceCount(), 6u);
    std::size_t coEdgeCount = 0;
    std::size_t pcurveCount = 0;
    for (std::size_t faceIndex = 0; faceIndex < shell.FaceCount(); ++faceIndex)
    {
        const BpxTpFace& face = shell.GetFace(faceIndex);
        const BpxTpWire& wire = face.OuterWire();
        for (std::size_t edgeIndex = 0; edgeIndex < wire.CoEdgeCount(); ++edgeIndex)
        {
            ++coEdgeCount;
            if (wire.GetCoEdge(edgeIndex).HasPCurve())
            {
                ++pcurveCount;
            }
        }
    }
    EXPECT_EQ(coEdgeCount, 24u);
    // 侧壁曲面在写 STEP 时按 B-spline 近似，读回后的参数化与 pcurve 不一致；
    // 两个平面端盖的 8 条边可以完整回读。
    EXPECT_EQ(pcurveCount, 8u);

    const BpxTpSolid& sourceSolid = *BpxSolid(solidResult.Value().Shape());
    const BpxTpShell& sourceShell = sourceSolid.OuterShell();
    const BpxTpFace* capFace = nullptr;
    for (std::size_t faceIndex = 0; faceIndex < sourceShell.FaceCount(); ++faceIndex)
    {
        const BpxTpFace& candidate = sourceShell.GetFace(faceIndex);
        if (dynamic_cast<const BpxPlaneSurface*>(&candidate.Surface()) == nullptr)
        {
            continue;
        }
        bool allPCurves = true;
        const BpxTpWire& candidateWire = candidate.OuterWire();
        for (std::size_t edgeIndex = 0; edgeIndex < candidateWire.CoEdgeCount(); ++edgeIndex)
        {
            allPCurves = allPCurves &&
                         candidateWire.GetCoEdge(edgeIndex).HasPCurve();
        }
        if (allPCurves)
        {
            capFace = &candidate;
            break;
        }
    }
    ASSERT_NE(capFace, nullptr);

    BpxHandle<BpxTpGraph> capRep(solidResult.Value().Shape().Rep(),
                                 BpxBorrowTag{});
    BpxShape capShape(capRep, const_cast<BpxTpFace*>(capFace));
    BpxSTEPWriter capWriter;
    BpxResult<std::string> capText = capWriter.WriteString(capShape);
    ASSERT_TRUE(capText.IsOk()) << capWriter.Log().ToString();

    BpxSTEPReader capReader;
    BpxResult<BpxShape> capRead = capReader.ReadString(capText.Value());
    ASSERT_TRUE(capRead.IsOk()) << capReader.Log().ToString();
    const BpxTpShape* readRoot = capRead.Value().Get();
    ASSERT_NE(readRoot, nullptr);
    if (readRoot->ShapeType() == BpxShapeType::Compound)
    {
        const BpxTpCompound& compound = static_cast<const BpxTpCompound&>(*readRoot);
        ASSERT_EQ(compound.ShapeCount(), 1u);
        readRoot = &compound.GetShape(0);
    }
    if (readRoot->ShapeType() == BpxShapeType::Shell)
    {
        const BpxTpShell& shellShape = static_cast<const BpxTpShell&>(*readRoot);
        ASSERT_EQ(shellShape.FaceCount(), 1u);
        readRoot = &shellShape.GetFace(0);
    }
    ASSERT_EQ(readRoot->ShapeType(), BpxShapeType::Face);
    const BpxTpFace& readCap = static_cast<const BpxTpFace&>(*readRoot);
    const BpxTpWire& readCapWire = readCap.OuterWire();
    ASSERT_EQ(readCapWire.CoEdgeCount(), 4u);
    std::size_t capPcurves = 0;
    for (std::size_t edgeIndex = 0; edgeIndex < readCapWire.CoEdgeCount(); ++edgeIndex)
    {
        if (readCapWire.GetCoEdge(edgeIndex).HasPCurve())
        {
            ++capPcurves;
        }
    }
    EXPECT_EQ(capPcurves, 4u);
}

BpxShape MakeNurbsSurfaceShell(
    const std::vector<std::vector<double>>& weights = {
        {1.0, 1.0, 1.0},
        {1.0, 1.0, 1.0},
        {1.0, 1.0, 1.0},
    })
{
    const std::vector<std::vector<BpxPoint3d>> net = {
        {BpxPoint3d(0.0, 0.0, 0.0), BpxPoint3d(5.0, 2.0, 0.0), BpxPoint3d(10.0, 0.0, 0.0)},
        {BpxPoint3d(0.0, 5.0, 1.0), BpxPoint3d(5.0, 7.0, 1.0), BpxPoint3d(10.0, 5.0, 1.0)},
        {BpxPoint3d(0.0, 10.0, 0.0), BpxPoint3d(5.0, 12.0, 0.0), BpxPoint3d(10.0, 10.0, 0.0)},
    };
    const std::vector<double> uKnots = {0.0, 0.0, 0.0, 1.0, 1.0, 1.0};
    const std::vector<double> vKnots = {0.0, 0.0, 0.0, 1.0, 1.0, 1.0};
    BpxHandle<BpxSurface3d> surface = BpxMakeHandle<BpxNurbsSurface>(
        net, weights, uKnots, vKnots, 2, 2);

    BpxShape wire = MakeSquareWire(BpxPoint3d(0.0, 0.0, 0.0),
                                   BpxPoint3d(10.0, 0.0, 0.0),
                                   BpxPoint3d(10.0, 10.0, 0.0),
                                   BpxPoint3d(0.0, 10.0, 0.0));
    BpxShape faceMaker = MakeFace(surface, wire);
    BpxShape shellMaker = MakeShell({faceMaker});
    return shellMaker;
}

BpxShape MakeNurbsEdgeShell(const std::vector<double>& weights =
                                std::vector<double>{1.0, 1.0, 1.0})
{
    const BpxPoint3d p0(0.0, 0.0, 0.0);
    const BpxPoint3d p1(10.0, 0.0, 0.0);
    const BpxPoint3d p2(10.0, 10.0, 0.0);
    const BpxPoint3d p3(0.0, 10.0, 0.0);

    BpxShape v0 = MakeVertex(p0);
    BpxShape v1 = MakeVertex(p1);
    BpxShape v2 = MakeVertex(p2);
    BpxShape v3 = MakeVertex(p3);

    const std::vector<BpxPoint3d> controlPoints = {
        p0, BpxPoint3d(5.0, 4.0, 0.0), p1};
    const std::vector<double> knots = {0.0, 0.0, 0.0, 1.0, 1.0, 1.0};
    BpxNurbsCurve curve(controlPoints, weights, knots, 2);

    BpxShape e01 = MakeEdge(v0, v1, curve, 0.0, 1.0);
    BpxShape e12 = MakeEdge(v1, v2,
                     BpxLine3d(p1, BpxVector3d(p2.X() - p1.X(),
                                                p2.Y() - p1.Y(),
                                                p2.Z() - p1.Z())), 0.0, 1.0);
    BpxShape e23 = MakeEdge(v2, v3,
                     BpxLine3d(p2, BpxVector3d(p3.X() - p2.X(),
                                                p3.Y() - p2.Y(),
                                                p3.Z() - p2.Z())), 0.0, 1.0);
    BpxShape e30 = MakeEdge(v3, v0,
                     BpxLine3d(p3, BpxVector3d(p0.X() - p3.X(),
                                                p0.Y() - p3.Y(),
                                                p0.Z() - p3.Z())), 0.0, 1.0);

    BpxShape wire = MakeWire({e01, e12, e23, e30}, true);
    BpxHandle<BpxSurface3d> surface = BpxMakeHandle<BpxPlaneSurface>(
        p0, BpxVector3d(1.0, 0.0, 0.0), BpxVector3d(0.0, 1.0, 0.0));
    BpxShape faceMaker = MakeFace(surface, wire);
    BpxShape shellMaker = MakeShell({faceMaker});
    return shellMaker;
}

BpxShape MakeAnalyticSurfaceShell()
{
    BpxShape wire = MakeSquareWire(BpxPoint3d(0.0, 0.0, 0.0),
                                   BpxPoint3d(10.0, 0.0, 0.0),
                                   BpxPoint3d(10.0, 10.0, 0.0),
                                   BpxPoint3d(0.0, 10.0, 0.0));

    BpxShape planeFace = MakeFace
        (BpxMakeHandle<BpxPlaneSurface>(BpxPoint3d(0.0, 0.0, 0.0),
                                        BpxVector3d(1.0, 0.0, 0.0),
                                        BpxVector3d(0.0, 1.0, 0.0)),
        wire);
    BpxShape cylinderFace = MakeFace
        (BpxMakeHandle<BpxCylinderSurface>(BpxPoint3d(0.0, 0.0, 0.0),
                                          BpxVector3d(0.0, 0.0, 1.0),
                                          10.0),
        wire);
    BpxShape sphereFace = MakeFace
        (BpxMakeHandle<BpxSphereSurface>(BpxPoint3d(0.0, 0.0, 0.0), 10.0),
        wire);
    BpxShape torusFace = MakeFace
        (BpxMakeHandle<BpxTorusSurface>(BpxPoint3d(0.0, 0.0, 0.0),
                                        BpxVector3d(0.0, 0.0, 1.0),
                                        10.0, 2.0),
        wire);

    BpxShape shellMaker = MakeShell({planeFace, cylinderFace,
                               sphereFace, torusFace});
    return shellMaker;
}
}  // namespace

TEST(BpxSTEP, NurbsSurfaceRoundTrip)
{
    BpxShape source = MakeNurbsSurfaceShell();
    ASSERT_EQ(source.ShapeType(), BpxShapeType::Shell);

    BpxSTEPWriter writer;
    BpxResult<std::string> text = writer.WriteString(source);
    ASSERT_TRUE(text.IsOk()) << writer.Log().ToString();
    EXPECT_NE(text.Value().find("B_SPLINE_SURFACE_WITH_KNOTS"), std::string::npos);

    BpxSTEPReader reader;
    BpxResult<BpxShape> read = reader.ReadString(text.Value());
    ASSERT_TRUE(read.IsOk()) << reader.Log().ToString();
    ASSERT_EQ(read.Value().ShapeType(), BpxShapeType::Shell);
    BpxShell shell(read.Value());
    ASSERT_EQ(shell->FaceCount(), 1u);
    EXPECT_NE(dynamic_cast<const BpxNurbsSurface*>(&shell->GetFace(0).Surface()),
              nullptr);
}

TEST(BpxSTEP, NurbsCurveRoundTrip)
{
    BpxShape source = MakeNurbsEdgeShell();
    ASSERT_EQ(source.ShapeType(), BpxShapeType::Shell);

    BpxSTEPWriter writer;
    BpxResult<std::string> text = writer.WriteString(source);
    ASSERT_TRUE(text.IsOk()) << writer.Log().ToString();
    EXPECT_NE(text.Value().find("B_SPLINE_CURVE_WITH_KNOTS"), std::string::npos);

    BpxSTEPReader reader;
    BpxResult<BpxShape> read = reader.ReadString(text.Value());
    ASSERT_TRUE(read.IsOk()) << reader.Log().ToString();
    ASSERT_EQ(read.Value().ShapeType(), BpxShapeType::Shell);
    BpxShell shell(read.Value());
    ASSERT_EQ(shell->FaceCount(), 1u);

    const BpxTpWire& wire = shell->GetFace(0).OuterWire();
    std::size_t nurbsCount = 0;
    for (std::size_t index = 0; index < wire.CoEdgeCount(); ++index)
    {
        if (dynamic_cast<const BpxNurbsCurve*>(&wire.GetCoEdge(index).GetEdge().Curve()) !=
            nullptr)
        {
            ++nurbsCount;
        }
    }
    EXPECT_EQ(nurbsCount, 1u);
}

TEST(BpxSTEP, RationalNurbsCurveRoundTrip)
{
    BpxShape source = MakeNurbsEdgeShell({1.0, 0.5, 1.0});
    BpxSTEPWriter writer;
    BpxResult<std::string> text = writer.WriteString(source);
    ASSERT_TRUE(text.IsOk()) << writer.Log().ToString();
    EXPECT_NE(text.Value().find("RATIONAL_B_SPLINE_CURVE"), std::string::npos);

    BpxSTEPReader reader;
    BpxResult<BpxShape> read = reader.ReadString(text.Value());
    ASSERT_TRUE(read.IsOk()) << reader.Log().ToString();
    BpxShell shell(read.Value());
    ASSERT_EQ(shell->FaceCount(), 1u);
    const BpxTpWire& wire = shell->GetFace(0).OuterWire();
    for (std::size_t index = 0; index < wire.CoEdgeCount(); ++index)
    {
        const BpxNurbsCurve* curve = dynamic_cast<const BpxNurbsCurve*>(
            &wire.GetCoEdge(index).GetEdge().Curve());
        if (curve != nullptr)
        {
            ASSERT_EQ(curve->Weights().size(), 3u);
            EXPECT_NEAR(curve->Weights()[1], 0.5, 1e-12);
            return;
        }
    }
    ADD_FAILURE() << "no NURBS curve survived the round trip";
}

TEST(BpxSTEP, RationalNurbsSurfaceRoundTrip)
{
    const std::vector<std::vector<double>> weights = {
        {1.0, 0.8, 1.0},
        {0.8, 0.5, 0.8},
        {1.0, 0.8, 1.0},
    };
    BpxShape source = MakeNurbsSurfaceShell(weights);
    BpxSTEPWriter writer;
    BpxResult<std::string> text = writer.WriteString(source);
    ASSERT_TRUE(text.IsOk()) << writer.Log().ToString();
    EXPECT_NE(text.Value().find("RATIONAL_B_SPLINE_SURFACE"), std::string::npos);

    BpxSTEPReader reader;
    BpxResult<BpxShape> read = reader.ReadString(text.Value());
    ASSERT_TRUE(read.IsOk()) << reader.Log().ToString();
    BpxShell shell(read.Value());
    ASSERT_EQ(shell->FaceCount(), 1u);
    const BpxNurbsSurface* surface = dynamic_cast<const BpxNurbsSurface*>(
        &shell->GetFace(0).Surface());
    ASSERT_NE(surface, nullptr);
    ASSERT_EQ(surface->Weights().size(), 3u);
    EXPECT_NEAR(surface->Weights()[1][1], 0.5, 1e-12);
}

TEST(BpxSTEP, AnalyticSurfaceRoundTrip)
{
    BpxShape source = MakeAnalyticSurfaceShell();
    ASSERT_EQ(source.ShapeType(), BpxShapeType::Shell);

    BpxSTEPWriter writer;
    BpxResult<std::string> text = writer.WriteString(source);
    ASSERT_TRUE(text.IsOk()) << writer.Log().ToString();
    EXPECT_NE(text.Value().find("PLANE("), std::string::npos);
    EXPECT_NE(text.Value().find("CYLINDRICAL_SURFACE"), std::string::npos);
    EXPECT_NE(text.Value().find("SPHERICAL_SURFACE"), std::string::npos);
    EXPECT_NE(text.Value().find("TOROIDAL_SURFACE"), std::string::npos);

    BpxSTEPReader reader;
    BpxResult<BpxShape> read = reader.ReadString(text.Value());
    ASSERT_TRUE(read.IsOk()) << reader.Log().ToString();
    BpxShell shell(read.Value());
    ASSERT_EQ(shell->FaceCount(), 4u);
    EXPECT_NE(dynamic_cast<const BpxPlaneSurface*>(&shell->GetFace(0).Surface()),
              nullptr);
    EXPECT_NE(dynamic_cast<const BpxCylinderSurface*>(&shell->GetFace(1).Surface()),
              nullptr);
    EXPECT_NE(dynamic_cast<const BpxSphereSurface*>(&shell->GetFace(2).Surface()),
              nullptr);
    EXPECT_NE(dynamic_cast<const BpxTorusSurface*>(&shell->GetFace(3).Surface()),
              nullptr);
}

TEST(BpxSTEP, MultipleRootsBecomeCompound)
{
    BpxShape first = MakeSolid(CubeFaceLoops());
    BpxShape second = MakeSolid(CubeFaceLoops());
    BpxShape maker = MakeCompound({first, second});
    BpxShape source = maker;
    ASSERT_EQ(source.ShapeType(), BpxShapeType::Compound);

    BpxSTEPWriter writer;
    BpxResult<std::string> text = writer.WriteString(source);
    ASSERT_TRUE(text.IsOk()) << writer.Log().ToString();

    BpxSTEPReader reader;
    BpxResult<BpxShape> read = reader.ReadString(text.Value());
    ASSERT_TRUE(read.IsOk()) << reader.Log().ToString();
    ASSERT_EQ(read.Value().ShapeType(), BpxShapeType::Compound);
    BpxCompound compound(read.Value());
    ASSERT_EQ(compound->ShapeCount(), 2u);
    EXPECT_EQ(compound->GetShape(0).ShapeType(), BpxShapeType::Solid);
    EXPECT_EQ(compound->GetShape(1).ShapeType(), BpxShapeType::Solid);
}

TEST(BpxSTEP, MultipleRootsCanReturnFirstWhenWrappingDisabled)
{
    BpxShape first = MakeSolid(CubeFaceLoops());
    BpxShape second = MakeSolid(CubeFaceLoops());
    BpxShape maker = MakeCompound({first, second});

    BpxSTEPWriter writer;
    BpxResult<std::string> text = writer.WriteString(maker);
    ASSERT_TRUE(text.IsOk()) << writer.Log().ToString();

    BpxSTEPReaderOptions options;
    options.WrapMultipleRoots = false;
    BpxSTEPReader reader(options);
    BpxResult<BpxShape> read = reader.ReadString(text.Value());
    ASSERT_TRUE(read.IsOk()) << reader.Log().ToString();
    EXPECT_EQ(read.Value().ShapeType(), BpxShapeType::Solid);
}

TEST(BpxSTEP, ProductStructureCanBeDisabled)
{
    BpxSTEPWriterOptions options;
    options.WriteProductStructure = false;
    BpxSTEPWriter writer(options);

    BpxResult<std::string> text = writer.WriteString(MakeCubeSolid());
    ASSERT_TRUE(text.IsOk()) << writer.Log().ToString();
    EXPECT_EQ(text.Value().find("ADVANCED_BREP_SHAPE_REPRESENTATION"),
              std::string::npos);

    BpxSTEPReader reader;
    BpxResult<BpxShape> read = reader.ReadString(text.Value());
    ASSERT_TRUE(read.IsOk()) << reader.Log().ToString();
    ASSERT_EQ(read.Value().ShapeType(), BpxShapeType::Solid);
    BpxSolid solid(read.Value());
    ASSERT_EQ(solid->OuterShell().FaceCount(), 6u);
}

TEST(BpxSTEP, ReadsUtf8BomPrefixedFile)
{
    BpxSTEPWriter writer;
    BpxResult<std::string> text = writer.WriteString(MakeCubeSolid());
    ASSERT_TRUE(text.IsOk()) << writer.Log().ToString();

    std::string withBom = "\xEF\xBB\xBF" + text.Value();
    BpxSTEPReader reader;
    BpxResult<BpxShape> read = reader.ReadString(withBom);
    ASSERT_TRUE(read.IsOk()) << reader.Log().ToString();
    EXPECT_EQ(read.Value().ShapeType(), BpxShapeType::Solid);
}

TEST(BpxSTEP, OpenShellCanBeRejected)
{
    BpxSTEPWriter writer;
    BpxResult<std::string> text = writer.WriteString(MakeCubeSolid());
    ASSERT_TRUE(text.IsOk()) << writer.Log().ToString();

    BpxSTEPReaderOptions options;
    options.AllowOpenShells = false;
    BpxSTEPReader reader(options);
    BpxResult<BpxShape> read = reader.ReadString(text.Value());
    EXPECT_FALSE(read.IsOk());
    EXPECT_TRUE(reader.Log().HasErrors());
}

TEST(BpxSTEP, RejectsNullShapeAndMalformedText)
{
    BpxSTEPWriter writer;
    BpxResult<std::string> text = writer.WriteString(BpxShape());
    EXPECT_FALSE(text.IsOk());
    EXPECT_EQ(text.Status(), BpxStatus::Unsupported);

    BpxSTEPReader reader;
    BpxResult<BpxShape> shape = reader.ReadString("not a step file");
    EXPECT_FALSE(shape.IsOk());
    EXPECT_EQ(shape.Status(), BpxStatus::InvalidInput);
    EXPECT_TRUE(reader.Log().HasErrors());
}
