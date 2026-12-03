/**
 * @file    test_BpxMakeSphere.cpp
 * @brief   解析球面：单张旋转曲面、两个极点、接缝边正反各一次、闭合流形、非法输入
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
#include "BpxIncrementalMesh.h"
#include "BpxMakeSphere.h"
#include "BpxRevolutionSurface.h"
#include "BpxSphereSurface.h"
#include "BpxTpEdge.h"
#include "BpxTpFace.h"
#include "BpxTpGraph.h"
#include "BpxTpIndex.h"
#include "BpxTpShell.h"
#include "BpxTpSolid.h"
#include "BpxTpStorage.h"
#include "BpxTpVertex.h"
#include "BpxTpWire.h"

#include <gtest/gtest.h>

#include "BpxSTEPReader.h"
#include "BpxSTEPWriter.h"

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <stdexcept>

TEST(BpxMakeSphere, BuildsSingleAnalyticFace)
{
    BpxMakeSphere maker(5.0);
    const BpxResult<BpxSolid> result = maker.Make();
    ASSERT_TRUE(result);
    ASSERT_EQ(result.Value().Shape().ShapeType(), BpxShapeType::Solid);

    const BpxTpSolid& solid = *result.Value().Data();
    const BpxTpShell& shell = solid.OuterShell();
    EXPECT_EQ(shell.FaceCount(), 1u);

    EXPECT_TRUE(IsClosedManifold(result.Value().Shape(), shell));

    // 唯一那张面必须是旋转曲面
    EXPECT_NE(
        dynamic_cast<const BpxRevolutionSurface*>(
            &shell.GetFace(0).Surface()),
        nullptr);

    const BpxTpStorage& storage = result.Value().Shape().Rep()->Storage();

    // 顶点只有两个极点：z = ±5
    EXPECT_EQ(storage.VertexCount(), 2u);
    for (const auto& entry : storage.Vertices())
    {
        const double z = entry.second->Point().Z();
        EXPECT_TRUE(std::fabs(z - 5.0) < 1e-9 ||
                    std::fabs(z + 5.0) < 1e-9);
    }

    // 只有一条边（经线），被唯一那张面正反各用一次
    ASSERT_EQ(storage.Edges().size(), 1u);
    const BpxTpFace& face = shell.GetFace(0);
    ASSERT_EQ(face.OuterWire().CoEdgeCount(), 2u);
    EXPECT_EQ(face.InnerWireCount(), 0u);

    const BpxTpCoEdge& first = face.OuterWire().GetCoEdge(0);
    const BpxTpCoEdge& second = face.OuterWire().GetCoEdge(1);
    EXPECT_TRUE(first.GetEdge().IsSame(second.GetEdge()));
    EXPECT_NE(first.Orientation(), second.Orientation());
}

TEST(BpxMakeSphere, CenterConstructorMovesPoles)
{
    BpxMakeSphere maker(BpxPoint3d(1.0, 2.0, 3.0), 2.0);
    const BpxResult<BpxSolid> result = maker.Make();
    ASSERT_TRUE(result);

    const BpxTpStorage& storage = result.Value().Shape().Rep()->Storage();
    EXPECT_EQ(storage.VertexCount(), 2u);

    for (const auto& entry : storage.Vertices())
    {
        const BpxPoint3d& point = entry.second->Point();
        EXPECT_NEAR(point.X(), 1.0, 1e-9);
        EXPECT_NEAR(point.Y(), 2.0, 1e-9);
        EXPECT_NEAR(std::fabs(point.Z() - 3.0), 2.0, 1e-9);
    }
}

TEST(BpxMakeSphere, SurfaceEvaluatesOnSphere)
{
    BpxMakeSphere maker(3.0);
    const BpxResult<BpxSolid> result = maker.Make();
    ASSERT_TRUE(result);

    const BpxTpFace& face =
        result.Value()->OuterShell().GetFace(0);
    const BpxSurface3d& surface = face.Surface();

    for (double u = 0.0; u <= 1.0; u += 0.25)
    {
        for (double v = 0.0; v <= 6.283185307179586; v += 0.5)
        {
            const BpxPoint3d point = surface.Value(u, v);
            const double radius = std::sqrt(
                point.X() * point.X() + point.Y() * point.Y()
                + point.Z() * point.Z());
            EXPECT_NEAR(radius, 3.0, 1e-9);
        }
    }
}

TEST(BpxMakeSphere, AnalyticSphereRoundTripsThroughSTEP)
{
    BpxMakeSphere maker(BpxPoint3d(0.0, 0.0, 0.0), 3.0);
    const BpxResult<BpxSolid> result = maker.Make();
    ASSERT_TRUE(result);

    const std::filesystem::path path =
        std::filesystem::temp_directory_path() /
        "librepx_make_sphere.stp";

    BpxSTEPWriter writer;
    ASSERT_TRUE(writer.WriteFile(path.string(), result.Value().Shape()));

    BpxSTEPReader reader;
    const BpxResult<BpxShape> read = reader.ReadFile(path.string());
    ASSERT_TRUE(read);

    std::remove(path.string().c_str());

    const BpxTpStorage& storage = read.Value().Rep()->Storage();
    EXPECT_EQ(storage.FaceCount(), 1u);

    bool hasSphere = false;
    for (const auto& entry : storage.Faces())
    {
        hasSphere = hasSphere ||
            dynamic_cast<const BpxSphereSurface*>(
                &entry.second->Surface()) != nullptr;
    }
    EXPECT_TRUE(hasSphere);
}

TEST(BpxMakeSphere, AnalyticFaceIsMeshable)
{
    BpxMakeSphere maker(5.0);
    const BpxResult<BpxSolid> result = maker.Make();
    ASSERT_TRUE(result);

    BpxIncrementalMesh mesher(0.1);
    ASSERT_TRUE(mesher.Perform(result.Value()->OuterShell()));
    EXPECT_GT(mesher.TriangleCount(), 0u);
}

TEST(BpxMakeSphere, RejectsInvalidArguments)
{
    EXPECT_THROW(BpxMakeSphere(0.0), std::invalid_argument);
    EXPECT_THROW(BpxMakeSphere(-2.0), std::invalid_argument);
}
