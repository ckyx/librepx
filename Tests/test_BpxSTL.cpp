/**
 * @file    test_BpxSTL.cpp
 * @brief   STL 读写（二进制 / ASCII / 自动判定 / 错误通道 / 形状入口）
 */
#include "BpxSTLOptions.h"

#include "TestShapes.h"
#include "BpxTypedShape.h"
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
#include "BpxSTLReader.h"
#include "BpxSTLWriter.h"

#include "BpxMesh.h"
#include "BpxMesh.h"
#include "BpxMesh.h"
#include "BpxMesh.h"
#include "BpxMesh.h"
#include "BpxShape.h"


#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace
{
/// 一个立方体的六个面，共 12 个三角形（每个面两个），节点不共享
BpxMesh MakeCubeMesh(double side)
{
    BpxMesh mesh;

    const double s = side;

    const double corners[8][3] = {
        {0.0, 0.0, 0.0}, {s, 0.0, 0.0}, {s, s, 0.0}, {0.0, s, 0.0},
        {0.0, 0.0, s}, {s, 0.0, s}, {s, s, s}, {0.0, s, s}};

    // 每个面：四个角 + 两个三角形（保证外向绕序）
    const int faces[6][4] = {
        {0, 3, 2, 1},  // z = 0
        {4, 5, 6, 7},  // z = s
        {0, 1, 5, 4},  // y = 0
        {1, 2, 6, 5},  // x = s
        {2, 3, 7, 6},  // y = s
        {3, 0, 4, 7}}; // x = 0

    for (const auto& face : faces)
    {
        for (int index : {0, 1, 2, 0, 2, 3})
        {
            const double* corner = corners[face[index]];
            mesh.Nodes().emplace_back(BpxPoint3d(corner[0], corner[1], corner[2]));
        }
    }

    for (std::uint32_t triangle = 0; triangle < 12; ++triangle)
    {
        const std::uint32_t base = triangle * 3;
        mesh.Triangles().push_back(BpxMeshTriangle{base, base + 1, base + 2});
    }

    mesh.SetStatus(BpxMeshStatus::Ok);

    return mesh;
}

/// 单个三角形（带节点法向），用于法向写读一致性
BpxMesh MakeSingleTriangle()
{
    BpxMesh mesh;

    mesh.Nodes().emplace_back(BpxPoint3d(0.0, 0.0, 0.0));
    mesh.Nodes().emplace_back(BpxPoint3d(10.0, 0.0, 0.0));
    mesh.Nodes().emplace_back(BpxPoint3d(0.0, 10.0, 0.0));

    const BpxVector3d normal(0.0, 0.0, 1.0);
    mesh.Normals().emplace_back(normal);
    mesh.Normals().emplace_back(normal);
    mesh.Normals().emplace_back(normal);

    mesh.Triangles().push_back(BpxMeshTriangle{0, 1, 2});
    mesh.SetStatus(BpxMeshStatus::Ok);

    return mesh;
}

void ExpectMeshClose(const BpxMesh& actual, const BpxMesh& expected, double tolerance)
{
    ASSERT_EQ(actual.Triangles().size(), expected.Triangles().size());
    ASSERT_EQ(actual.Nodes().size(), expected.Nodes().size());

    for (std::size_t i = 0; i < expected.Nodes().size(); ++i)
    {
        EXPECT_NEAR(actual.Nodes()[i].X(), expected.Nodes()[i].X(), tolerance);
        EXPECT_NEAR(actual.Nodes()[i].Y(), expected.Nodes()[i].Y(), tolerance);
        EXPECT_NEAR(actual.Nodes()[i].Z(), expected.Nodes()[i].Z(), tolerance);
    }
}

/// 测试临时文件：同一目录下的固定名，跑完即删
std::string TempPath(const std::string& name)
{
    return std::string(LIBREPX_TEST_DATA_DIR) + "/../_stl_tmp_" + name;
}
}  // namespace

// STL-01：二进制往返（12 三角形立方体）
TEST(STL_01_BinaryRoundTrip, GeometryAndCountsPreserved)
{
    const BpxMesh cube = MakeCubeMesh(20.0);

    BpxSTLWriterOptions writeOptions;
    writeOptions.Format = BpxSTLFormat::Binary;

    BpxSTLWriter writer(writeOptions);
    BpxResult<std::string> bytes = writer.WriteString(cube);

    ASSERT_TRUE(bytes.IsOk()) << writer.Log().ToString();
    ASSERT_EQ(bytes.Value().size(), 84u + 12u * 50u);

    BpxSTLReader reader;
    BpxResult<BpxMesh> mesh = reader.ReadString(bytes.Value());

    ASSERT_TRUE(mesh.IsOk()) << reader.Log().ToString();
    EXPECT_EQ(mesh.Value().Triangles().size(), 12u);
    EXPECT_EQ(mesh.Value().Nodes().size(), 36u);
    EXPECT_TRUE(mesh.Value().HasNodeNormals());

    ExpectMeshClose(mesh.Value(), cube, 1e-4);
}

// STL-02：ASCII 往返 + 自动判定走 ASCII 分支
TEST(STL_02_AsciiRoundTrip, DetectAsciiByKeyword)
{
    const BpxMesh cube = MakeCubeMesh(30.0);

    BpxSTLWriterOptions writeOptions;
    writeOptions.Format = BpxSTLFormat::Ascii;
    writeOptions.SolidName = "cube";

    BpxSTLWriter writer(writeOptions);
    BpxResult<std::string> text = writer.WriteString(cube);

    ASSERT_TRUE(text.IsOk()) << writer.Log().ToString();
    EXPECT_NE(text.Value().find("solid cube"), std::string::npos);
    EXPECT_NE(text.Value().find("endsolid cube"), std::string::npos);
    EXPECT_EQ(BpxSTLReader::DetectFormat(text.Value()), BpxSTLFormat::Ascii);

    BpxSTLReader reader;
    BpxResult<BpxMesh> mesh = reader.ReadString(text.Value());

    ASSERT_TRUE(mesh.IsOk()) << reader.Log().ToString();
    EXPECT_EQ(mesh.Value().Triangles().size(), 12u);
    ExpectMeshClose(mesh.Value(), cube, 1e-6);
}

// STL-03：面法向一致性（写进去的 (0,0,1) 读回来仍是单位 +Z）
TEST(STL_03_FacetNormalsAround, NormalIsWrittenAndRead)
{
    const BpxMesh triangle = MakeSingleTriangle();

    BpxSTLWriterOptions writeOptions;
    writeOptions.Format = BpxSTLFormat::Binary;

    BpxSTLWriter writer(writeOptions);
    BpxResult<std::string> bytes = writer.WriteString(triangle);
    ASSERT_TRUE(bytes.IsOk()) << writer.Log().ToString();

    BpxSTLReader reader;
    BpxResult<BpxMesh> mesh = reader.ReadString(bytes.Value());
    ASSERT_TRUE(mesh.IsOk()) << reader.Log().ToString();

    ASSERT_TRUE(mesh.Value().HasNodeNormals());

    for (const BpxMeshNormal& normal : mesh.Value().Normals())
    {
        EXPECT_NEAR(normal.X(), 0.0, 1e-6);
        EXPECT_NEAR(normal.Y(), 0.0, 1e-6);
        EXPECT_NEAR(normal.Z(), 1.0, 1e-6);
    }
}

// STL-04：关闭面法向时 Normals 留空，下游走平面着色
TEST(STL_04_WithoutFacetNormals, NormalsStayEmpty)
{
    const BpxMesh cube = MakeCubeMesh(10.0);

    BpxSTLWriterOptions writeOptions;
    writeOptions.Format = BpxSTLFormat::Ascii;

    BpxSTLWriter writer(writeOptions);
    BpxResult<std::string> text = writer.WriteString(cube);
    ASSERT_TRUE(text.IsOk()) << writer.Log().ToString();

    BpxSTLReaderOptions readOptions;
    readOptions.UseFacetNormals = false;

    BpxSTLReader reader(readOptions);
    BpxResult<BpxMesh> mesh = reader.ReadString(text.Value());

    ASSERT_TRUE(mesh.IsOk()) << reader.Log().ToString();
    EXPECT_FALSE(mesh.Value().HasNodeNormals());
    EXPECT_EQ(mesh.Value().Triangles().size(), 12u);
}

// STL-05：退化面片丢弃 + 顶点反向开关
TEST(STL_05_DegenerateAndFlip, SkipDegenerateThenFlipWinding)
{
    // 一个正常三角形 + 一个三点共线的退化三角形
    BpxMesh mesh;

    mesh.Nodes().emplace_back(BpxPoint3d(0.0, 0.0, 0.0));
    mesh.Nodes().emplace_back(BpxPoint3d(10.0, 0.0, 0.0));
    mesh.Nodes().emplace_back(BpxPoint3d(0.0, 10.0, 0.0));

    mesh.Nodes().emplace_back(BpxPoint3d(0.0, 0.0, 0.0));
    mesh.Nodes().emplace_back(BpxPoint3d(5.0, 0.0, 0.0));
    mesh.Nodes().emplace_back(BpxPoint3d(10.0, 0.0, 0.0));

    mesh.Triangles().push_back(BpxMeshTriangle{0, 1, 2});
    mesh.Triangles().push_back(BpxMeshTriangle{3, 4, 5});
    mesh.SetStatus(BpxMeshStatus::Ok);

    BpxSTLWriterOptions writeOptions;
    writeOptions.Format = BpxSTLFormat::Binary;

    BpxSTLWriter writer(writeOptions);
    BpxResult<std::string> bytes = writer.WriteString(mesh);
    ASSERT_TRUE(bytes.IsOk()) << writer.Log().ToString();

    BpxSTLReader reader;
    BpxResult<BpxMesh> read = reader.ReadString(bytes.Value());
    ASSERT_TRUE(read.IsOk()) << reader.Log().ToString();

    // 退化面片被丢，只剩一个三角形
    EXPECT_EQ(read.Value().Triangles().size(), 1u);

    BpxSTLReaderOptions flipOptions;
    flipOptions.FlipFacets = true;

    BpxSTLReader flipping(flipOptions);
    BpxResult<BpxMesh> flipped = flipping.ReadString(bytes.Value());
    ASSERT_TRUE(flipped.IsOk()) << flipping.Log().ToString();

    ASSERT_EQ(flipped.Value().Nodes().size(), 3u);

    // 反向绕序：第二个与第三个顶点互换
    EXPECT_NEAR(flipped.Value().Nodes()[1].X(), 0.0, 1e-6);
    EXPECT_NEAR(flipped.Value().Nodes()[1].Y(), 10.0, 1e-6);
    EXPECT_NEAR(flipped.Value().Nodes()[2].X(), 10.0, 1e-6);
}

// STL-06：错误通道——缺失文件 / 空内容 / 截断 / 空网格
TEST(STL_06_ErrorChannels, NotFoundAndMalformed)
{
    BpxSTLReader reader;

    BpxResult<BpxMesh> missing = reader.ReadFile(TempPath("definitely_absent.stl"));
    EXPECT_EQ(missing.Status(), BpxStatus::NotFound);

    BpxResult<BpxMesh> empty = reader.ReadString(std::string());
    EXPECT_EQ(empty.Status(), BpxStatus::EmptyShape);

    // 声明 2 个面片但只给 1 个面片的数据
    std::string truncated(84 + 50, '\0');
    const std::uint32_t declared = 2;
    truncated.replace(80, 4, reinterpret_cast<const char*>(&declared), 4);

    BpxResult<BpxMesh> broken = reader.ReadString(truncated);
    EXPECT_EQ(broken.Status(), BpxStatus::InvalidInput);
    EXPECT_TRUE(reader.Log().HasErrors());

    BpxSTLWriter writer;
    BpxResult<std::string> noTriangle = writer.WriteString(BpxMesh());
    EXPECT_EQ(noTriangle.Status(), BpxStatus::EmptyShape);
}

// STL-07：文件入口 + BpxShape 入口（空形状返回 EmptyShape）
TEST(STL_07_FileAndShapeEntry, WriteReadFileAndRejectNullShape)
{
    const BpxMesh cube = MakeCubeMesh(12.5);

    BpxSTLWriterOptions writeOptions;
    writeOptions.Format = BpxSTLFormat::Binary;

    BpxSTLWriter writer(writeOptions);
    BpxResult<bool> written = writer.WriteFile(TempPath("cube.stl"), cube);
    ASSERT_TRUE(written.IsOk()) << writer.Log().ToString();

    BpxSTLReader reader;
    BpxResult<BpxMesh> mesh = reader.ReadFile(TempPath("cube.stl"));
    ASSERT_TRUE(mesh.IsOk()) << reader.Log().ToString();
    EXPECT_EQ(mesh.Value().Triangles().size(), 12u);

    BpxSTLWriter shapeWriter;
    BpxShape nullShape;
    EXPECT_EQ(shapeWriter.WriteString(nullShape).Status(), BpxStatus::InvalidInput);

    std::remove(TempPath("cube.stl").c_str());
}

// STL-08：形状入口真正走 BpxIncrementalMesh（单位正方形面 → 2 三角形）
TEST(STL_08_ShapeToMesh, PlanarFaceBecomesTwoTriangles)
{
    const std::vector<BpxPoint3d> quad = {
        BpxPoint3d(0.0, 0.0, 0.0),
        BpxPoint3d(10.0, 0.0, 0.0),
        BpxPoint3d(10.0, 10.0, 0.0),
        BpxPoint3d(0.0, 10.0, 0.0)};

    BpxShape faceShape = MakePlanarFace(quad);
    BpxFace face(faceShape);
    ASSERT_TRUE(face);
    BpxSTLWriterOptions options;
    options.Format = BpxSTLFormat::Binary;
    options.SegmentsPerEdge = 16;

    BpxSTLWriter writer(options);
    BpxResult<std::string> bytes = writer.WriteString(faceShape);
    ASSERT_TRUE(bytes.IsOk()) << writer.Log().ToString();

    // 二进制长度与面片数自洽
    ASSERT_GE(bytes.Value().size(), 84u);
    const std::uint32_t count = *reinterpret_cast<const std::uint32_t*>(bytes.Value().data() + 80);
    EXPECT_EQ(count, 2u);
    EXPECT_EQ(bytes.Value().size(), 84u + static_cast<std::size_t>(count) * 50u);

    BpxSTLReader reader;
    BpxResult<BpxMesh> mesh = reader.ReadString(bytes.Value());
    ASSERT_TRUE(mesh.IsOk()) << reader.Log().ToString();
    EXPECT_EQ(mesh.Value().Triangles().size(), 2u);
}
