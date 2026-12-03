/**
 * @file    test_BpxMakeCylinder.cpp
 * @brief   圆柱拉伸结果：三张面、圆轮廓端盖 pcurve、轴线位置与非法输入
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
#include "BpxCircle2d.h"
#include "BpxCircle3d.h"
#include "BpxLinearSweepSurface.h"
#include "BpxMakeCylinder.h"
#include "BpxPlaneSurface.h"
#include "BpxTpFace.h"
#include "BpxTpGraph.h"
#include "BpxTpIndex.h"
#include "BpxTpShell.h"
#include "BpxTpSolid.h"
#include "BpxTpStorage.h"

#include <gtest/gtest.h>

#include <stdexcept>

TEST(BpxMakeCylinder, ProducesThreeFacesAndClosedShell)
{
    BpxMakeCylinder maker(4.0, 10.0);
    const BpxResult<BpxSolid> result = maker.Make();
    ASSERT_TRUE(result);
    ASSERT_EQ(result.Value().Shape().ShapeType(), BpxShapeType::Solid);

    const BpxTpSolid& solid = *result.Value().Data();
    const BpxTpShell& shell = solid.OuterShell();
    EXPECT_EQ(shell.FaceCount(), 3u);

    EXPECT_TRUE(
        IsClosedManifold(result.Value().Shape(), shell));

    // 侧面来自圆沿 +Z 的线性扫掠
    EXPECT_NE(
        dynamic_cast<const BpxLinearSweepSurface*>(&shell.GetFace(0).Surface()),
        nullptr);

    const BpxTpFace& top = shell.GetFace(shell.FaceCount() - 1);
    const BpxPlaneSurface* topPlane =
        dynamic_cast<const BpxPlaneSurface*>(&top.Surface());
    ASSERT_NE(topPlane, nullptr);
    EXPECT_NEAR(topPlane->Origin().Z(), 10.0, 1e-9);

    // 端盖 pcurve 是圆，半径 4
    ASSERT_TRUE(top.HasPCurves());
    const BpxTpCoEdge& coEdge = top.OuterWire().GetCoEdge(0);
    ASSERT_TRUE(coEdge.HasPCurve());
    const BpxCircle2d* circle =
        dynamic_cast<const BpxCircle2d*>(coEdge.PCurve());
    ASSERT_NE(circle, nullptr);
    EXPECT_DOUBLE_EQ(circle->Radius(), 4.0);
}

TEST(BpxMakeCylinder, BaseCenterMovesAxis)
{
    BpxMakeCylinder maker(BpxPoint3d(5.0, -3.0, 2.0), 1.5, 4.0);
    const BpxResult<BpxSolid> result = maker.Make();
    ASSERT_TRUE(result);

    const BpxTpShell& shell = result.Value()->OuterShell();
    ASSERT_EQ(shell.FaceCount(), 3u);

    const BpxTpFace& bottom = shell.GetFace(shell.FaceCount() - 2);
    const BpxPlaneSurface* bottomPlane =
        dynamic_cast<const BpxPlaneSurface*>(&bottom.Surface());
    ASSERT_NE(bottomPlane, nullptr);
    EXPECT_NEAR(bottomPlane->Origin().Z(), 2.0, 1e-9);

    const BpxTpFace& top = shell.GetFace(shell.FaceCount() - 1);
    const BpxPlaneSurface* topPlane =
        dynamic_cast<const BpxPlaneSurface*>(&top.Surface());
    ASSERT_NE(topPlane, nullptr);
    EXPECT_NEAR(topPlane->Origin().Z(), 6.0, 1e-9);
}

TEST(BpxMakeCylinder, RejectsNonPositiveRadiusOrHeight)
{
    EXPECT_THROW(BpxMakeCylinder(0.0, 5.0), std::invalid_argument);
    EXPECT_THROW(BpxMakeCylinder(3.0, 0.0), std::invalid_argument);
    EXPECT_THROW(BpxMakeCylinder(-1.0, 5.0), std::invalid_argument);
}
