/**
 * @file  test_BpxEllipse3d.cpp
 * @brief 椭圆曲线：参数方程、投影反算、退化为圆、构造校验
 * @ingroup Tests
 */

#include "BpxEllipse2d.h"
#include "BpxEllipse3d.h"
#include "BpxPoint2d.h"
#include "BpxPoint3d.h"
#include "BpxVector3d.h"

#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

using BpxNsGeometry::BpxEllipse2d;
using BpxNsGeometry::BpxEllipse3d;
using BpxNsMath::BpxPoint2d;
using BpxNsMath::BpxPoint3d;
using BpxNsMath::BpxVector3d;

namespace
{

constexpr double kPi = 3.14159265358979323846;

TEST(BpxEllipse3d, ParametricPointsLieOnSemiAxes)
{
    const BpxEllipse3d ellipse(
        BpxPoint3d(1.0, 2.0, 3.0), BpxVector3d(0.0, 0.0, 1.0),
        BpxVector3d(1.0, 0.0, 0.0), 5.0, 3.0);

    const BpxPoint3d start = ellipse.Value(0.0);
    EXPECT_NEAR(start.X(), 6.0, 1e-12);
    EXPECT_NEAR(start.Y(), 2.0, 1e-12);
    EXPECT_NEAR(start.Z(), 3.0, 1e-12);

    const BpxPoint3d quarter = ellipse.Value(kPi / 2.0);
    EXPECT_NEAR(quarter.X(), 1.0, 1e-12);
    EXPECT_NEAR(quarter.Y(), 5.0, 1e-12);
}

TEST(BpxEllipse3d, ProjectRoundTripsParameter)
{
    const BpxEllipse3d ellipse(
        BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(0.3, 0.5, 0.8),
        BpxVector3d(1.0, 0.0, 0.0), 7.0, 4.0);

    for (int i = 0; i < 12; ++i)
    {
        const double parameter = i * kPi / 6.0;
        const BpxPoint3d point = ellipse.Value(parameter);
        EXPECT_NEAR(ellipse.Project(point), parameter, 1e-9);
    }
}

TEST(BpxEllipse3d, EqualSemiAxesBehaveAsCircle)
{
    const BpxEllipse3d ellipse(
        BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(0.0, 0.0, 1.0),
        BpxVector3d(1.0, 0.0, 0.0), 4.0, 4.0);

    EXPECT_NEAR(ellipse.Eccentricity(), 0.0, 1e-12);

    const BpxPoint3d point = ellipse.Value(0.7);
    EXPECT_NEAR(point.X() * point.X() + point.Y() * point.Y(), 16.0, 1e-12);
}

TEST(BpxEllipse3d, InclinedCylinderCutUsesSquareRootAxisRatio)
{
    // 半径 3 的圆柱，被与轴线夹角 60° 的平面斜切：短轴 3，长轴 3/cos60° = 6
    const double radius = 3.0;
    const double angle = kPi / 3.0;
    const double major = radius / std::cos(angle);

    const BpxEllipse3d ellipse(
        BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(0.0, 0.0, 1.0),
        BpxVector3d(1.0, 0.0, 0.0), major, radius);

    EXPECT_NEAR(ellipse.MajorRadius(), 6.0, 1e-12);
    EXPECT_NEAR(ellipse.MinorRadius(), 3.0, 1e-12);
    EXPECT_NEAR(ellipse.Eccentricity(), std::sqrt(3.0) / 2.0, 1e-12);
}

TEST(BpxEllipse3d, InvalidInputsThrow)
{
    EXPECT_THROW(
        BpxEllipse3d(BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(0.0, 0.0, 0.0), BpxVector3d(1.0, 0.0, 0.0), 1.0, 1.0),
        std::invalid_argument);
    EXPECT_THROW(
        BpxEllipse3d(BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(0.0, 0.0, 1.0),
                     BpxVector3d(0.0, 0.0, 2.0), 1.0, 1.0),
        std::invalid_argument);
    EXPECT_THROW(
        BpxEllipse3d(BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(0.0, 0.0, 1.0),
                     BpxVector3d(1.0, 0.0, 0.0), 0.0, 1.0),
        std::invalid_argument);
    EXPECT_THROW(
        BpxEllipse3d(BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(0.0, 0.0, 1.0),
                     BpxVector3d(1.0, 0.0, 0.0), 1.0, -2.0),
        std::invalid_argument);
}

TEST(BpxEllipse2d, ParametricPointsAndClockwise)
{
    const BpxEllipse2d ellipse(BpxPoint2d(1.0, 2.0), 5.0, 2.0);

    const BpxPoint2d start = ellipse.Value(0.0);
    EXPECT_NEAR(start.U(), 6.0, 1e-12);
    EXPECT_NEAR(start.V(), 2.0, 1e-12);

    const BpxEllipse2d reversed(BpxPoint2d(1.0, 2.0), 5.0, 2.0, 0.0, true);
    const BpxPoint2d mirrored = reversed.Value(kPi / 2.0);
    EXPECT_NEAR(mirrored.U(), 1.0, 1e-12);
    EXPECT_NEAR(mirrored.V(), 0.0, 1e-12);
}

TEST(BpxEllipse2d, InvalidInputsThrow)
{
    EXPECT_THROW(BpxEllipse2d(BpxPoint2d(0.0, 0.0), 0.0, 1.0), std::invalid_argument);
    EXPECT_THROW(BpxEllipse2d(BpxPoint2d(0.0, 0.0), 1.0, 0.0), std::invalid_argument);
}

}  // namespace
