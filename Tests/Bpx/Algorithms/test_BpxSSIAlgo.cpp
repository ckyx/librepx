/**
 * @file  test_BpxSSIAlgo.cpp
 * @brief 曲面精确求交：交线必须是解析曲线，且满足两侧曲面方程
 * @ingroup Tests
 */

#include "BpxCircle3d.h"
#include "BpxConeSurface.h"
#include "BpxCylinderSurface.h"
#include "BpxEllipse3d.h"
#include "BpxLine3d.h"
#include "BpxPlaneSurface.h"
#include "BpxSSIAlgo.h"
#include "BpxSphereSurface.h"

#include <gtest/gtest.h>

#include <cmath>

using BpxNsAlgorithms::BpxSSIAlgo;
using BpxNsAlgorithms::BpxSSIResult;
using BpxNsFoundation::BpxStatus;
using BpxNsGeometry::BpxCircle3d;
using BpxNsGeometry::BpxConeSurface;
using BpxNsGeometry::BpxCylinderSurface;
using BpxNsGeometry::BpxEllipse3d;
using BpxNsGeometry::BpxLine3d;
using BpxNsGeometry::BpxPlaneSurface;
using BpxNsGeometry::BpxPoint3d;
using BpxNsGeometry::BpxSphereSurface;
using BpxNsGeometry::BpxVector3d;

namespace
{

constexpr double kPi = 3.14159265358979323846;
const double kTolerance = 1e-9;

TEST(BpxSSIAlgo, PlanePlaneGivesLine)
{
    const BpxPlaneSurface ground(
        BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(1.0, 0.0, 0.0), BpxVector3d(0.0, 1.0, 0.0));
    const BpxPlaneSurface wall(
        BpxPoint3d(1.0, 0.0, 0.0), BpxVector3d(0.0, 1.0, 0.0), BpxVector3d(0.0, 0.0, 1.0));

    const BpxSSIResult result = BpxSSIAlgo::Intersect(ground, wall, kTolerance);
    ASSERT_EQ(result.Status, BpxStatus::Ok);
    ASSERT_EQ(result.Curves.size(), 1u);

    const BpxLine3d* line = dynamic_cast<const BpxLine3d*>(result.Curves[0].Curve.Get());
    ASSERT_NE(line, nullptr);
    EXPECT_NEAR(std::fabs(line->Direction().X()), 0.0, 1e-12);
    EXPECT_NEAR(std::fabs(line->Direction().Y()), 1.0, 1e-12);
    EXPECT_NEAR(std::fabs(line->Direction().Z()), 0.0, 1e-12);

    const BpxPoint3d point = line->Value(0.0);
    EXPECT_NEAR(point.X(), 1.0, 1e-12);
    EXPECT_NEAR(point.Z(), 0.0, 1e-12);
}

TEST(BpxSSIAlgo, PlaneCylinderOrthogonalGivesCircle)
{
    const BpxPlaneSurface plane(
        BpxPoint3d(0.0, 0.0, 5.0), BpxVector3d(1.0, 0.0, 0.0), BpxVector3d(0.0, 1.0, 0.0));
    const BpxCylinderSurface cylinder(
        BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(0.0, 0.0, 1.0), 3.0);

    const BpxSSIResult result = BpxSSIAlgo::Intersect(plane, cylinder, kTolerance);
    ASSERT_EQ(result.Status, BpxStatus::Ok);
    ASSERT_EQ(result.Curves.size(), 1u);

    const BpxCircle3d* circle = dynamic_cast<const BpxCircle3d*>(result.Curves[0].Curve.Get());
    ASSERT_NE(circle, nullptr);
    EXPECT_NEAR(circle->Radius(), 3.0, 1e-12);
    EXPECT_NEAR(circle->Center().Z(), 5.0, 1e-12);

    const BpxPoint3d point = circle->Value(0.7);
    EXPECT_NEAR(std::sqrt(point.X() * point.X() + point.Y() * point.Y()), 3.0, 1e-12);
    EXPECT_NEAR(point.Z(), 5.0, 1e-12);
}

TEST(BpxSSIAlgo, InclinedCylinderCutGivesEllipse)
{
    // 平面法向与圆柱轴线夹角 60° → 半轴 R / cos60° = 2R
    const BpxVector3d normal(std::sin(kPi / 3.0), 0.0, std::cos(kPi / 3.0));
    const BpxPlaneSurface plane(
        BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(0.0, 1.0, 0.0), normal.Cross(BpxVector3d(0.0, 1.0, 0.0)));
    const BpxCylinderSurface cylinder(
        BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(0.0, 0.0, 1.0), 3.0);

    const BpxSSIResult result = BpxSSIAlgo::Intersect(plane, cylinder, kTolerance);
    ASSERT_EQ(result.Status, BpxStatus::Ok);
    ASSERT_EQ(result.Curves.size(), 1u);

    const BpxEllipse3d* ellipse = dynamic_cast<const BpxEllipse3d*>(result.Curves[0].Curve.Get());
    ASSERT_NE(ellipse, nullptr);
    EXPECT_NEAR(ellipse->MajorRadius(), 6.0, 1e-9);
    EXPECT_NEAR(ellipse->MinorRadius(), 3.0, 1e-12);

    for (int i = 0; i < 8; ++i)
    {
        const BpxPoint3d point = ellipse->Value(i * kPi / 4.0);
        EXPECT_NEAR(std::sqrt(point.X() * point.X() + point.Y() * point.Y()), 3.0, 1e-9);
    }
}

TEST(BpxSSIAlgo, PlaneSphereGivesCircleOfChordRadius)
{
    const BpxPlaneSurface plane(
        BpxPoint3d(0.0, 0.0, 3.0), BpxVector3d(1.0, 0.0, 0.0), BpxVector3d(0.0, 1.0, 0.0));
    const BpxSphereSurface sphere(BpxPoint3d(0.0, 0.0, 0.0), 5.0);

    const BpxSSIResult result = BpxSSIAlgo::Intersect(plane, sphere, kTolerance);
    ASSERT_EQ(result.Status, BpxStatus::Ok);
    ASSERT_EQ(result.Curves.size(), 1u);

    const BpxCircle3d* circle = dynamic_cast<const BpxCircle3d*>(result.Curves[0].Curve.Get());
    ASSERT_NE(circle, nullptr);
    EXPECT_NEAR(circle->Radius(), 4.0, 1e-12);
}

TEST(BpxSSIAlgo, CoaxialCylindersAreCoincident)
{
    const BpxCylinderSurface first(
        BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(0.0, 0.0, 1.0), 3.0);
    const BpxCylinderSurface second(
        BpxPoint3d(0.0, 0.0, 4.0), BpxVector3d(0.0, 0.0, 2.0), 3.0);

    const BpxSSIResult result = BpxSSIAlgo::Intersect(first, second, kTolerance);
    EXPECT_EQ(result.Status, BpxStatus::Ok);
    EXPECT_TRUE(result.Coincident);
    EXPECT_TRUE(result.Curves.empty());
}

TEST(BpxSSIAlgo, ParallelAxisGivesTwoGeneratrices)
{
    // 平面 z = 0，圆柱轴线 (1,0,0) 落在平面内且过 (0,2,0)：两条母线距轴线 ±R
    const BpxPlaneSurface plane(
        BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(1.0, 0.0, 0.0), BpxVector3d(0.0, 1.0, 0.0));
    const BpxCylinderSurface cylinder(
        BpxPoint3d(0.0, 2.0, 0.0), BpxVector3d(1.0, 0.0, 0.0), 3.0);

    const BpxSSIResult result = BpxSSIAlgo::Intersect(plane, cylinder, kTolerance);
    ASSERT_EQ(result.Status, BpxStatus::Ok);
    ASSERT_EQ(result.Curves.size(), 2u);

    for (const auto& curve : result.Curves)
    {
        const BpxLine3d* line = dynamic_cast<const BpxLine3d*>(curve.Curve.Get());
        ASSERT_NE(line, nullptr);
        EXPECT_NEAR(std::fabs(line->Origin().Y() - 2.0), 3.0, 1e-12);
        EXPECT_NEAR(line->Origin().Z(), 0.0, 1e-12);
    }
}

TEST(BpxSSIAlgo, ConeIsUnsupported)
{
    const BpxPlaneSurface plane(
        BpxPoint3d(0.0, 0.0, 2.0), BpxVector3d(1.0, 0.0, 0.0), BpxVector3d(0.0, 1.0, 0.0));
    const BpxConeSurface cone(
        BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(0.0, 0.0, 1.0), 1.0, kPi / 6.0);

    const BpxSSIResult result = BpxSSIAlgo::Intersect(plane, cone, kTolerance);
    EXPECT_EQ(result.Status, BpxStatus::Unsupported);
    EXPECT_TRUE(result.Curves.empty());
}

}  // namespace
