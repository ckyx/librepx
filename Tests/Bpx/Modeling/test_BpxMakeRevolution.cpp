/**
 * @file    test_BpxMakeRevolution.cpp
 * @brief   旋转建模：整周矩形（环面体）、局部角端盖、非法输入、旋转曲线包装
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
#include "BpxCircle3d.h"
#include "BpxLine3d.h"
#include "BpxMakePrimary.h"
#include "BpxMakeRevolution.h"
#include "BpxPlaneSurface.h"
#include "BpxRevolutionSurface.h"
#include "BpxRotatedCurve3d.h"
#include "BpxTpEdge.h"
#include "BpxTpFace.h"
#include "BpxTpGraph.h"
#include "BpxTpShell.h"
#include "BpxTpSolid.h"
#include "BpxTpStorage.h"
#include "BpxTpVertex.h"
#include "BpxTpWire.h"

#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

namespace
{

/// XZ 平面上的矩形：x ∈ [1, 3]，z ∈ [0, 2]，CCW（从 +Y 看）
BpxShape MakeRectangleProfile()
{
    return BpxMakePrimary(
        {BpxPoint3d(1.0, 0.0, 0.0),
         BpxPoint3d(3.0, 0.0, 0.0),
         BpxPoint3d(3.0, 0.0, 2.0),
         BpxPoint3d(1.0, 0.0, 2.0)}).Shape();
}

}  // namespace

TEST(BpxMakeRevolution, FullTurnProducesClosedShellWithoutCaps)
{
    BpxMakeRevolution maker(
        MakeRectangleProfile(),
        BpxPoint3d(0.0, 0.0, 0.0),
        BpxVector3d(0.0, 0.0, 1.0));

    const BpxResult<BpxSolid> result = maker.Make();
    ASSERT_TRUE(result);

    const BpxTpShell& shell = result.Value()->OuterShell();

    // 4 条轮廓边各一张侧面，整周没有端盖
    EXPECT_EQ(shell.FaceCount(), 4u);
    EXPECT_TRUE(IsClosedManifold(result.Value().Shape(), shell));

    // 边 = 4 条轮廓接缝 + 4 条闭合环边；顶点 = 轮廓顶点 4 个（整周不复制）
    const BpxTpStorage& storage = result.Value().Shape().Rep()->Storage();
    EXPECT_EQ(storage.Edges().size(), 8u);
    EXPECT_EQ(storage.Vertices().size(), 4u);

    // 侧面必须是旋转曲面，且轴向就是 Z
    const BpxRevolutionSurface* side =
        dynamic_cast<const BpxRevolutionSurface*>(
            &shell.GetFace(0).Surface());
    ASSERT_NE(side, nullptr);
    EXPECT_NEAR(side->AxisDirection().Z(), 1.0, 1e-12);

    // 4 条环边（圆）都是整周，且首尾是同一个顶点
    int rings = 0;
    for (const auto& entry : storage.Edges())
    {
        const BpxTpEdge& edge = *entry.second;
        if (dynamic_cast<const BpxCircle3d*>(&edge.Curve()) == nullptr)
        {
            continue;
        }
        ++rings;
        EXPECT_NEAR(edge.LastParameter() - edge.FirstParameter(),
                    6.283185307179586, 1e-12);
        EXPECT_TRUE(edge.StartVertex().IsSame(edge.EndVertex()));
    }
    EXPECT_EQ(rings, 4);
}

TEST(BpxMakeRevolution, PartialAngleAddsTwoPlanarCaps)
{
    BpxMakeRevolution maker(
        MakeRectangleProfile(),
        BpxPoint3d(0.0, 0.0, 0.0),
        BpxVector3d(0.0, 0.0, 1.0),
        1.5707963267948966);

    const BpxResult<BpxSolid> result = maker.Make();
    ASSERT_TRUE(result);

    const BpxTpShell& shell = result.Value()->OuterShell();
    EXPECT_EQ(shell.FaceCount(), 6u);
    EXPECT_TRUE(IsClosedManifold(result.Value().Shape(), shell));

    int planar = 0;
    int revolution = 0;
    for (std::size_t index = 0; index < shell.FaceCount(); ++index)
    {
        const BpxSurface3d& surface = shell.GetFace(index).Surface();
        planar += dynamic_cast<const BpxPlaneSurface*>(&surface) ? 1 : 0;
        revolution += dynamic_cast<const BpxRevolutionSurface*>(&surface) ? 1 : 0;
    }
    EXPECT_EQ(planar, 2);
    EXPECT_EQ(revolution, 4);

    // 起始端盖在 y=0 平面，终止端盖在 x=0 平面（绕 +Z 转 90°）
    int atYZero = 0;
    int atXZero = 0;
    for (std::size_t index = 0; index < shell.FaceCount(); ++index)
    {
        const BpxPlaneSurface* plane =
            dynamic_cast<const BpxPlaneSurface*>(
                &shell.GetFace(index).Surface());
        if (plane == nullptr)
        {
            continue;
        }
        const BpxPoint3d& origin = plane->Origin();
        atYZero += std::fabs(origin.Y()) < 1e-9 ? 1 : 0;
        atXZero += std::fabs(origin.X()) < 1e-9 ? 1 : 0;
    }
    EXPECT_EQ(atYZero, 1);
    EXPECT_EQ(atXZero, 1);
}

TEST(BpxMakeRevolution, RotatedCurveMatchesRevolutionSurface)
{
    BpxLine3d line(BpxPoint3d(2.0, 0.0, 0.0), BpxVector3d(0.0, 0.0, 1.0));
    BpxRotatedCurve3d rotated(
        line, BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(0.0, 0.0, 1.0),
        1.5707963267948966);

    const BpxPoint3d point = rotated.Value(0.0);
    EXPECT_NEAR(point.X(), 0.0, 1e-12);
    EXPECT_NEAR(point.Y(), 2.0, 1e-12);
    EXPECT_NEAR(point.Z(), 0.0, 1e-12);

    // 与原曲线的参数区间一致，便于边直接复用
    EXPECT_DOUBLE_EQ(rotated.Clone()->Value(0.5).Y(), 2.0);
    EXPECT_EQ(rotated.Basis().Value(1.0).Z(), 1.0);
}

TEST(BpxMakeRevolution, RejectsInvalidArguments)
{
    BpxShape profile = MakeRectangleProfile();
    const BpxPoint3d origin(0.0, 0.0, 0.0);

    EXPECT_THROW(
        BpxMakeRevolution(profile, origin, BpxVector3d(0.0, 0.0, 0.0)),
        std::invalid_argument);
    EXPECT_THROW(
        BpxMakeRevolution(profile, origin, BpxVector3d(0.0, 0.0, 1.0), 0.0),
        std::invalid_argument);
    EXPECT_THROW(
        BpxMakeRevolution(profile, origin, BpxVector3d(0.0, 0.0, 1.0),
                          7.0),
        std::invalid_argument);
}
