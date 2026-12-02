/**
 * @file  test_BpxSurfaceDerivativeAlgo.cpp
 * @brief 曲面一/二阶偏导与主曲率：解析曲面、Bézier 解析、NURBS 数值回退
 */
#include <gtest/gtest.h>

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

#include "BpxBezierSurface.h"
#include "BpxCylinderSurface.h"
#include "BpxMath.h"
#include "BpxNurbsSurface.h"
#include "BpxPlaneSurface.h"
#include "BpxPoint3d.h"
#include "BpxSphereSurface.h"
#include "BpxSurfaceDerivativeAlgo.h"
#include "BpxTorusSurface.h"
#include "BpxVector3d.h"

#include <cmath>
#include <vector>

namespace
{
constexpr double kPi = 3.141592653589793238462643383279502884;

BpxVector3d Difference(const BpxPoint3d& from, const BpxPoint3d& to)
{
    return BpxNsMath::VectorBetween(from, to);
}

BpxVector3d NumericSecondU(const BpxSurface3d& surface, double u, double v,
                           double h)
{
    return BpxNsMath::Add(
               Difference(surface.Value(u, v), surface.Value(u + h, v)),
               Difference(surface.Value(u, v), surface.Value(u - h, v))) *
           (1.0 / (h * h));
}

BpxVector3d NumericSecondV(const BpxSurface3d& surface, double u, double v,
                           double h)
{
    return BpxNsMath::Add(
               Difference(surface.Value(u, v), surface.Value(u, v + h)),
               Difference(surface.Value(u, v), surface.Value(u, v - h))) *
           (1.0 / (h * h));
}

BpxVector3d NumericMixed(const BpxSurface3d& surface, double u, double v,
                         double h)
{
    const BpxPoint3d pp = surface.Value(u + h, v + h);
    const BpxPoint3d pm = surface.Value(u + h, v - h);
    const BpxPoint3d mp = surface.Value(u - h, v + h);
    const BpxPoint3d mm = surface.Value(u - h, v - h);

    return BpxNsMath::Add(Difference(pm, pp), Difference(mp, mm)) *
           (1.0 / (4.0 * h * h));
}

void ExpectVectorNear(const BpxVector3d& actual, const BpxVector3d& expected,
                      double tolerance)
{
    EXPECT_NEAR(actual.X(), expected.X(), tolerance);
    EXPECT_NEAR(actual.Y(), expected.Y(), tolerance);
    EXPECT_NEAR(actual.Z(), expected.Z(), tolerance);
}
}  // namespace

TEST(SurfaceDerivative2, PlaneHasZeroSecondDerivativeAndZeroCurvature)
{
    const BpxPlaneSurface plane(BpxPoint3d(1.0, -2.0, 3.0),
                                BpxVector3d(2.0, 0.0, 0.0),
                                BpxVector3d(0.0, 3.0, 0.0));

    const BpxSurfaceDerivative derivative =
        BpxSurfaceDerivativeAlgo::Evaluate(plane, 0.37, 0.81);

    ASSERT_TRUE(derivative.Valid);
    ASSERT_TRUE(derivative.Analytic);
    ASSERT_TRUE(derivative.CurvatureValid);

    EXPECT_NEAR(derivative.Duu.Length(), 0.0, 1e-15);
    EXPECT_NEAR(derivative.Duv.Length(), 0.0, 1e-15);
    EXPECT_NEAR(derivative.Dvv.Length(), 0.0, 1e-15);
    EXPECT_NEAR(derivative.GaussianCurvature, 0.0, 1e-15);
    EXPECT_NEAR(derivative.MeanCurvature, 0.0, 1e-15);
    EXPECT_NEAR(derivative.MaxAbsPrincipalCurvature(), 0.0, 1e-15);
    EXPECT_NEAR(derivative.UnitNormal.Z(), 1.0, 1e-15);
}

TEST(SurfaceDerivative2, CylinderHasOneZeroPrincipalCurvature)
{
    const BpxCylinderSurface cylinder(BpxPoint3d(0.0, 0.0, 0.0),
                                      BpxVector3d(0.0, 0.0, 1.0),
                                      2.0);
    const double u = 0.7;
    const double v = 3.1;
    const BpxSurfaceDerivative derivative =
        BpxSurfaceDerivativeAlgo::Evaluate(cylinder, u, v);

    ASSERT_TRUE(derivative.Valid);
    ASSERT_TRUE(derivative.Analytic);
    ASSERT_TRUE(derivative.CurvatureValid);

    EXPECT_NEAR(derivative.Du.Length(), 2.0, 1e-12);
    EXPECT_NEAR(derivative.Dv.Length(), 1.0, 1e-12);
    EXPECT_NEAR(derivative.Duu.Length(), 2.0, 1e-12);
    EXPECT_NEAR(derivative.Duv.Length(), 0.0, 1e-12);
    EXPECT_NEAR(derivative.Dvv.Length(), 0.0, 1e-12);

    EXPECT_NEAR(derivative.GaussianCurvature, 0.0, 1e-12);
    EXPECT_NEAR(derivative.MinPrincipalCurvature, 0.0, 1e-12);
    EXPECT_NEAR(derivative.MaxPrincipalCurvature, 0.5, 1e-12);
    EXPECT_NEAR(derivative.MeanCurvature, 0.25, 1e-12);

    const BpxVector3d surfaceNormal = cylinder.Normal(u, v).Normalized();
    EXPECT_NEAR(BpxNsMath::Dot(derivative.UnitNormal, surfaceNormal), 1.0,
                1e-12);
}

TEST(SurfaceDerivative2, SphereCurvatureIsInverseRadius)
{
    const double radius = 3.0;
    const BpxSphereSurface sphere(BpxPoint3d(1.0, -2.0, 3.0), radius);
    const double u = 2.1;
    const double v = 1.2;
    const BpxSurfaceDerivative derivative =
        BpxSurfaceDerivativeAlgo::Evaluate(sphere, u, v);

    ASSERT_TRUE(derivative.Valid);
    ASSERT_TRUE(derivative.Analytic);
    ASSERT_TRUE(derivative.CurvatureValid);

    const double expected = 1.0 / radius;
    EXPECT_NEAR(derivative.MinPrincipalCurvature, expected, 1e-12);
    EXPECT_NEAR(derivative.MaxPrincipalCurvature, expected, 1e-12);
    EXPECT_NEAR(derivative.MeanCurvature, expected, 1e-12);
    EXPECT_NEAR(derivative.GaussianCurvature, expected * expected, 1e-12);

    const BpxVector3d surfaceNormal = sphere.Normal(u, v).Normalized();
    EXPECT_NEAR(BpxNsMath::Dot(derivative.UnitNormal, surfaceNormal), 1.0,
                1e-12);
}

TEST(SurfaceDerivative2, SpherePoleIsReportedAsSingular)
{
    const BpxSphereSurface sphere(BpxPoint3d(0.0, 0.0, 0.0), 3.0);
    const BpxSurfaceDerivative derivative =
        BpxSurfaceDerivativeAlgo::Evaluate(sphere, 1.0, 0.0);

    ASSERT_TRUE(derivative.Valid);
    EXPECT_FALSE(derivative.CurvatureValid);
    EXPECT_NEAR(derivative.UnitNormal.Z(), 1.0, 1e-12);
}

TEST(SurfaceDerivative2, TorusOuterEquatorHasExpectedPrincipalCurvatures)
{
    const double major = 5.0;
    const double minor = 1.0;
    const BpxTorusSurface torus(BpxPoint3d(0.0, 0.0, 0.0),
                                BpxVector3d(0.0, 0.0, 1.0),
                                major, minor);

    const BpxSurfaceDerivative derivative =
        BpxSurfaceDerivativeAlgo::Evaluate(torus, 0.3, 0.0);

    ASSERT_TRUE(derivative.Valid);
    ASSERT_TRUE(derivative.Analytic);
    ASSERT_TRUE(derivative.CurvatureValid);

    EXPECT_NEAR(derivative.MinPrincipalCurvature, 1.0 / (major + minor),
                1e-12);
    EXPECT_NEAR(derivative.MaxPrincipalCurvature, 1.0 / minor, 1e-12);
    EXPECT_NEAR(derivative.GaussianCurvature,
                1.0 / (minor * (major + minor)), 1e-12);
}

TEST(SurfaceDerivative2, BezierSecondDerivativesMatchFiniteDifferences)
{
    const std::vector<std::vector<BpxPoint3d>> net = {
        {BpxPoint3d(0.0, 0.0, 0.0), BpxPoint3d(0.0, 1.0, 0.5),
         BpxPoint3d(0.0, 2.0, 0.0)},
        {BpxPoint3d(1.0, 0.0, 0.4), BpxPoint3d(1.0, 1.0, 1.2),
         BpxPoint3d(1.0, 2.0, 0.1)},
        {BpxPoint3d(2.0, 0.0, -0.2), BpxPoint3d(2.0, 1.0, 0.6),
         BpxPoint3d(2.0, 2.0, 0.3)},
    };

    const BpxBezierSurface bezier(net);
    const double u = 0.37;
    const double v = 0.61;
    const double h = 1e-3;
    const BpxSurfaceDerivative derivative =
        BpxSurfaceDerivativeAlgo::Evaluate(bezier, u, v);

    ASSERT_TRUE(derivative.Valid);
    ASSERT_TRUE(derivative.Analytic);
    ASSERT_TRUE(derivative.CurvatureValid);

    ExpectVectorNear(derivative.Duu, NumericSecondU(bezier, u, v, h), 2e-4);
    ExpectVectorNear(derivative.Duv, NumericMixed(bezier, u, v, h), 2e-4);
    ExpectVectorNear(derivative.Dvv, NumericSecondV(bezier, u, v, h), 2e-4);

    EXPECT_NEAR(derivative.UnitNormal.Length(), 1.0, 1e-12);
    EXPECT_TRUE(std::isfinite(derivative.GaussianCurvature));
    EXPECT_TRUE(std::isfinite(derivative.MeanCurvature));
}

TEST(SurfaceDerivative2, NurbsUsesNumericFallbackButKeepsCurvatureConsistent)
{
    const std::vector<std::vector<BpxPoint3d>> net = {
        {BpxPoint3d(0.0, 0.0, 0.0), BpxPoint3d(0.0, 1.0, 0.0),
         BpxPoint3d(0.0, 2.0, 0.0)},
        {BpxPoint3d(1.0, 0.0, 0.0), BpxPoint3d(1.0, 1.0, 0.0),
         BpxPoint3d(1.0, 2.0, 0.0)},
        {BpxPoint3d(2.0, 0.0, 0.0), BpxPoint3d(2.0, 1.0, 0.0),
         BpxPoint3d(2.0, 2.0, 0.0)},
    };

    const std::vector<std::vector<double>> weights = {
        {1.0, 1.0, 1.0}, {1.0, 1.0, 1.0}, {1.0, 1.0, 1.0}};
    const std::vector<double> knots = {0.0, 0.0, 0.0, 1.0, 1.0, 1.0};

    const BpxNurbsSurface nurbs(net, weights, knots, knots, 2, 2);
    const BpxSurfaceDerivative derivative =
        BpxSurfaceDerivativeAlgo::Evaluate(nurbs, 0.3, 0.7);

    ASSERT_TRUE(derivative.Valid);
    EXPECT_FALSE(derivative.Analytic);
    ASSERT_TRUE(derivative.CurvatureValid);

    // 平面 NURBS 的 K/H 应为零；数值二阶导只允许噪声量级
    EXPECT_NEAR(derivative.GaussianCurvature, 0.0, 1e-6);
    EXPECT_NEAR(derivative.MeanCurvature, 0.0, 1e-6);
    EXPECT_NEAR(derivative.UnitNormal.Z(), 1.0, 1e-10);
}
