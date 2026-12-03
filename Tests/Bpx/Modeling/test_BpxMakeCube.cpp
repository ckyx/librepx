/**
 * @file    test_BpxMakeCube.cpp
 * @brief   立方体/长方体三种构造方式、拓扑计数、几何位置与非法输入
 */
#include "Support.h"
#include "BpxNs.h"

using namespace BpxNsFoundation;
using namespace BpxNsMath;
using namespace BpxNsGeometry;
using namespace BpxNsShape;
using namespace BpxNsTopology;
using namespace BpxNsModeling;
using namespace TestSupport;
#include "BpxMakeCube.h"
#include "BpxSTEPWriter.h"
#include "BpxTpFace.h"
#include "BpxTpGraph.h"
#include "BpxTpIndex.h"
#include "BpxTpShell.h"
#include "BpxTpSolid.h"
#include "BpxTpStorage.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <stdexcept>


// 只验证写出：立方体的端盖带 pcurve，当前 BpxSTEPReader 读这类实体时返回空形状，
// 回读用例等 reader 补齐 PCURVE 后再加。
TEST(BpxMakeCube, WritesSTEPFile)
{
    BpxMakeCube maker(BpxPoint3d(1.0, 2.0, 3.0), 2.0, 4.0, 6.0);
    const BpxResult<BpxSolid> result = maker.Make();
    ASSERT_TRUE(result);

    const std::filesystem::path path =
        std::filesystem::temp_directory_path() / "librepx_make_cube.stp";

    BpxSTEPWriter writer;
    ASSERT_TRUE(writer.WriteFile(path.string(), result.Value().Shape()))
        << path.string();

    ASSERT_TRUE(std::filesystem::exists(path));
    EXPECT_GT(std::filesystem::file_size(path), 0u);

    std::filesystem::remove(path);
}

TEST(BpxMakeCube, CenteredCubeHasSixFaces)
{
    BpxMakeCube maker(10.0);
    const BpxResult<BpxSolid> result = maker.Make();
    ASSERT_TRUE(result);
    ASSERT_EQ(result.Value().Shape().ShapeType(), BpxShapeType::Solid);

    const BpxTpSolid& solid = *result.Value().Data();
    const BpxTpShell& shell = solid.OuterShell();
    EXPECT_EQ(shell.FaceCount(), 6u);

    const BpxTpStorage& storage =
        result.Value().Shape().Rep()->Storage();

    EXPECT_EQ(storage.VertexCount(), 8u);
    EXPECT_EQ(storage.EdgeCount(), 12u);
    EXPECT_EQ(storage.CoEdgeCount(), 24u);
    EXPECT_EQ(storage.FaceCount(), 6u);
    EXPECT_EQ(storage.SolidCount(), 1u);

    EXPECT_TRUE(
        IsClosedManifold(result.Value().Shape(), shell));

    const BpxTpFace& top = shell.GetFace(shell.FaceCount() - 1);
    const BpxPlaneSurface* topPlane =
        dynamic_cast<const BpxPlaneSurface*>(&top.Surface());
    ASSERT_NE(topPlane, nullptr);
    EXPECT_DOUBLE_EQ(topPlane->Origin().Z(), 5.0);

}

TEST(BpxMakeCube, CornerAndBoxConstructorsMatchGeometry)
{
    BpxMakeCube cornerCube(BpxPoint3d(1.0, 2.0, 3.0), 4.0);
    const BpxResult<BpxSolid> cornerResult = cornerCube.Make();
    ASSERT_TRUE(cornerResult);
    EXPECT_EQ(cornerResult.Value()->OuterShell().FaceCount(), 6u);

    BpxMakeCube box(BpxPoint3d(-1.0, -2.0, -3.0), 2.0, 4.0, 6.0);
    const BpxResult<BpxSolid> boxResult = box.Make();
    ASSERT_TRUE(boxResult);
    EXPECT_EQ(boxResult.Value()->OuterShell().FaceCount(), 6u);

    const BpxTpShell& shell = boxResult.Value()->OuterShell();
    double maxX = -1e30;
    double maxZ = -1e30;

    for (std::size_t f = 0; f < shell.FaceCount(); ++f)
    {
        const BpxTpFace& face = shell.GetFace(f);

        for (std::size_t i = 0; i < face.OuterWire().CoEdgeCount(); ++i)
        {
            const BpxPoint3d point = face.OuterWire().GetCoEdge(i)
                .GetEdge().Curve().Value(
                    face.OuterWire().GetCoEdge(i).GetEdge()
                        .FirstParameter());
            maxX = std::max(maxX, point.X());
            maxZ = std::max(maxZ, point.Z());
        }
    }

    EXPECT_DOUBLE_EQ(maxX, 1.0);
    EXPECT_DOUBLE_EQ(maxZ, 3.0);
}

TEST(BpxMakeCube, RejectsNonPositiveSize)
{
    EXPECT_THROW(BpxMakeCube(0.0), std::invalid_argument);
    EXPECT_THROW(BpxMakeCube(-2.0), std::invalid_argument);
    EXPECT_THROW(
        BpxMakeCube(BpxPoint3d(0.0, 0.0, 0.0), 1.0, 0.0, 1.0),
        std::invalid_argument);
}

