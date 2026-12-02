/**
 * @file  test_BpxSTEPGridPlate.cpp
 * @brief 真实 CAD 件（complex2.stp：两件薄壁格栅板）的回归用例（用例编号 GP-xx）
 *
 * 背景：这一件曾出现「有的面不封闭」——4 个面（外环 10 点 + 5 个三角/多边形大孔，
 * 相邻孔之间只剩 2.0~2.45 宽的窄筋）在旧桥接算法下变成 TriangulationFailed、
 * 0 三角形。修复后必须锁死以下不变量，否则同类几何会静默退回：
 *
 *   1. 结构：compound 下 2 个 solid，每个 38 面，ShapeCheck 0 issue；
 *   2. 完整性：**每个面都能出三角形**（旧的失败面会在这里 0 三角形暴露）；
 *   3. 薄壁面：5 个内环的面合并成 46 点闭环，平面边界三角化稳定为 44 个
 *      三角形，不得退化成整面填实。
 *
 * 说明：平面是零曲率简单曲面，按约束只使用裁剪环边界点，允许长条三角形，
 * 不在平面内补质量网格点。
 */
#include "BpxIncrementalMesh.h"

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
#include "BpxShape.h"
#include "BpxShapeCheckAlgo.h"
#include "BpxSTEPReader.h"
#include "BpxTpCompound.h"
#include "BpxTpFace.h"
#include "BpxTpShell.h"
#include "BpxTpSolid.h"

#include <gtest/gtest.h>

#include <cstddef>
#include <string>

#ifndef LIBREPX_TEST_DATA_DIR
#define LIBREPX_TEST_DATA_DIR "data"
#endif

namespace
{
std::string GridPlatePath()
{
    return std::string(LIBREPX_TEST_DATA_DIR) + "/complex4.stp";
}

/// 两件薄壁格栅板：每件 38 面
constexpr std::size_t kFacesPerSolid = 38;
/// 带 5 个内环的薄壁面：平面是零曲率简单曲面，只使用裁剪环边界点，
/// 耳切/翻边后稳定为 44 个三角形；允许长条单元，不补内部质量点。
constexpr std::size_t kThinWallTriangleCount = 44;

/** @brief 一次性读入被测件，供各用例共享（BpxResult 无默认构造，故就地初始化） */
struct GridPlate
{
    BpxSTEPReader reader;
    BpxResult<BpxShape> result = reader.ReadFile(GridPlatePath());

    const BpxTpCompound* Compound() const
    {
        return dynamic_cast<const BpxTpCompound*>(result.Value().Get());
    }
};
}  // namespace

TEST(BpxSTEPGridPlate, GP01_ReadsTwoSolidsWithoutTopologyIssues)
{
    GridPlate plate;
    ASSERT_TRUE(plate.result.IsOk())
        << BpxStatusMessage(plate.result.Status()) << " path=" << GridPlatePath();

    const BpxTpCompound* compound = plate.Compound();
    ASSERT_NE(compound, nullptr);
    ASSERT_EQ(compound->ShapeCount(), std::size_t(2));

    for (std::size_t i = 0; i < compound->ShapeCount(); ++i)
    {
        const BpxTpSolid* solid =
            dynamic_cast<const BpxTpSolid*>(&compound->GetShape(i));
        ASSERT_NE(solid, nullptr) << "child " << i << " is not a solid";

        EXPECT_EQ(solid->OuterShell().FaceCount(), kFacesPerSolid);

        const BpxShapeCheckReport report = BpxShapeCheckAlgo::Check(*solid);
        EXPECT_EQ(report.IssueCount(), std::size_t(0)) << report.ToString();
    }
}

TEST(BpxSTEPGridPlate, GP02_EveryFaceProducesTriangles)
{
    GridPlate plate;
    ASSERT_TRUE(plate.result.IsOk())
        << BpxStatusMessage(plate.result.Status()) << " path=" << GridPlatePath();

    const BpxTpCompound* compound = plate.Compound();
    ASSERT_NE(compound, nullptr);

    BpxIncrementalMesh mesh;
    std::size_t failedFaces = 0;

    for (std::size_t i = 0; i < compound->ShapeCount(); ++i)
    {
        const BpxTpSolid* solid =
            dynamic_cast<const BpxTpSolid*>(&compound->GetShape(i));
        ASSERT_NE(solid, nullptr);
        const BpxTpShell& shell = solid->OuterShell();

        for (std::size_t f = 0; f < shell.FaceCount(); ++f)
        {
            mesh.Clear();
            mesh.PerformFace(shell.GetFace(f));
            const BpxMesh& faceMesh = mesh.MeshAt(0);

            // 旧 bug 的表现就是 status=TriangulationFailed 且 tris=0。
            if (faceMesh.Status() != BpxMeshStatus::Ok || faceMesh.Triangles().empty())
                ++failedFaces;

            EXPECT_EQ(faceMesh.Status(), BpxMeshStatus::Ok)
                << "solid " << i << " face " << f;
            EXPECT_FALSE(faceMesh.Triangles().empty())
                << "solid " << i << " face " << f;
        }
    }

    EXPECT_EQ(failedFaces, std::size_t(0));
}

TEST(BpxSTEPGridPlate, GP03_ThinWallFacesKeepStableTriangleCount)
{
    GridPlate plate;
    ASSERT_TRUE(plate.result.IsOk())
        << BpxStatusMessage(plate.result.Status()) << " path=" << GridPlatePath();

    const BpxTpCompound* compound = plate.Compound();
    ASSERT_NE(compound, nullptr);

    BpxIncrementalMesh mesh;
    std::size_t thinWallFaces = 0;

    for (std::size_t i = 0; i < compound->ShapeCount(); ++i)
    {
        const BpxTpSolid* solid =
            dynamic_cast<const BpxTpSolid*>(&compound->GetShape(i));
        ASSERT_NE(solid, nullptr);
        const BpxTpShell& shell = solid->OuterShell();

        for (std::size_t f = 0; f < shell.FaceCount(); ++f)
        {
            const BpxTpFace& face = shell.GetFace(f);
            if (face.InnerWireCount() != 5)
                continue;

            ++thinWallFaces;

            mesh.Clear();
            mesh.PerformFace(face);
            const BpxMesh& faceMesh = mesh.MeshAt(0);

            EXPECT_EQ(faceMesh.Status(), BpxMeshStatus::Ok)
                << "solid " << i << " face " << f;
            EXPECT_EQ(faceMesh.Triangles().size(), kThinWallTriangleCount)
                << "solid " << i << " face " << f;
        }
    }

    // 两件各 2 个薄壁面：这 4 个面就是当年"不封闭"的那几张。
    EXPECT_EQ(thinWallFaces, std::size_t(4));
}
