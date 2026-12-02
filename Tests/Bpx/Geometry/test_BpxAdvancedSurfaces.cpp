/**
 * @file  test_BpxAdvancedSurfaces.cpp
 * @brief Bézier / NURBS / 圆柱 / 球 / 圆环 / 旋转曲面单元测试
 *
 * 覆盖目标：
 *   1. Bézier：双线性控制网的四角与中心、平面片法向恒定、解析法向、Clone；
 *   2. NURBS：一次单位权重退化为双线性 Bézier、有理二次曲面有限值/单位法向、Clone；
 *   3. 解析曲面：圆柱/球/圆环的半径不变式、解析单位法向、Clone；
 *   4. 旋转曲面：平行于轴的直线母线生成圆柱、有限差分单位法向；
 *   5. 构造校验与类型约束。
 *
 * 容差约定：解析曲面的点/法向用 1e-9；有限差分法向（NURBS / 旋转曲面）用 1e-5。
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
#include "BpxLine3d.h"
#include "BpxNurbsSurface.h"
#include "BpxPoint3d.h"
#include "BpxRevolutionSurface.h"
#include "BpxSphereSurface.h"
#include "BpxSurface3d.h"
#include "BpxTorusSurface.h"
#include "BpxVector3d.h"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <type_traits>
#include <vector>

namespace
{
constexpr double kAnalyticTol = 1e-9;
constexpr double kFiniteDifferenceTol = 1e-5;
constexpr double kPi = 3.141592653589793238462643383279502884;

void ExpectPointNear(
    const BpxPoint3d& actual,
    const BpxPoint3d& expected,
    double tolerance = kAnalyticTol)
{
    EXPECT_NEAR(actual.X(), expected.X(), tolerance);
    EXPECT_NEAR(actual.Y(), expected.Y(), tolerance);
    EXPECT_NEAR(actual.Z(), expected.Z(), tolerance);
}

void ExpectVectorNear(
    const BpxVector3d& actual,
    const BpxVector3d& expected,
    double tolerance = kAnalyticTol)
{
    EXPECT_NEAR(actual.X(), expected.X(), tolerance);
    EXPECT_NEAR(actual.Y(), expected.Y(), tolerance);
    EXPECT_NEAR(actual.Z(), expected.Z(), tolerance);
}

void ExpectFinite(const BpxPoint3d& point)
{
    EXPECT_TRUE(std::isfinite(point.X()));
    EXPECT_TRUE(std::isfinite(point.Y()));
    EXPECT_TRUE(std::isfinite(point.Z()));
}

void ExpectFinite(const BpxVector3d& vector)
{
    EXPECT_TRUE(std::isfinite(vector.X()));
    EXPECT_TRUE(std::isfinite(vector.Y()));
    EXPECT_TRUE(std::isfinite(vector.Z()));
}

BpxVector3d VectorBetween(
    const BpxPoint3d& from,
    const BpxPoint3d& to)
{
    return BpxVector3d(
        to.X() - from.X(),
        to.Y() - from.Y(),
        to.Z() - from.Z());
}

double Dot(const BpxVector3d& a, const BpxVector3d& b)
{
    return a.X() * b.X() + a.Y() * b.Y() + a.Z() * b.Z();
}

/// 双线性正方形控制网：u 沿 X、v 沿 Y，平面 z = 0
std::vector<std::vector<BpxPoint3d>> MakeBilinearNet()
{
    return {
        {BpxPoint3d(0.0, 0.0, 0.0), BpxPoint3d(0.0, 2.0, 0.0)},
        {BpxPoint3d(3.0, 0.0, 0.0), BpxPoint3d(3.0, 2.0, 0.0)},
    };
}

/// 非退化双三次控制网：u 沿 X、v 沿 Y，z 方向起伏
std::vector<std::vector<BpxPoint3d>> MakeBicubicNet()
{
    return {
        {BpxPoint3d(0.0, 0.0, 0.0), BpxPoint3d(0.0, 1.0, 0.4),
         BpxPoint3d(0.0, 2.0, -0.3), BpxPoint3d(0.0, 3.0, 0.2)},
        {BpxPoint3d(1.0, 0.0, 0.3), BpxPoint3d(1.0, 1.0, 1.0),
         BpxPoint3d(1.0, 2.0, 0.8), BpxPoint3d(1.0, 3.0, -0.4)},
        {BpxPoint3d(2.0, 0.0, -0.2), BpxPoint3d(2.0, 1.0, 0.7),
         BpxPoint3d(2.0, 2.0, 1.2), BpxPoint3d(2.0, 3.0, 0.5)},
        {BpxPoint3d(3.0, 0.0, 0.4), BpxPoint3d(3.0, 1.0, -0.3),
         BpxPoint3d(3.0, 2.0, 0.6), BpxPoint3d(3.0, 3.0, 0.1)},
    };
}

std::vector<std::vector<double>> MakeUnitWeights()
{
    return {
        {1.0, 1.0},
        {1.0, 1.0},
    };
}

}  // namespace

// ------------------------------------------------------------------ Bézier

TEST(BezierSurface, BilinearCornersAndCenter)
{
    const std::vector<std::vector<BpxPoint3d>> net = MakeBilinearNet();
    const BpxBezierSurface surface(net);

    ExpectPointNear(surface.Value(0.0, 0.0), net[0][0]);
    ExpectPointNear(surface.Value(1.0, 0.0), net[1][0]);
    ExpectPointNear(surface.Value(0.0, 1.0), net[0][1]);
    ExpectPointNear(surface.Value(1.0, 1.0), net[1][1]);

    // 双线性插值的中心 = 四个控制点的平均值
    ExpectPointNear(surface.Value(0.5, 0.5), BpxPoint3d(1.5, 1.0, 0.0));

    EXPECT_EQ(surface.RowCount(), 2u);
    EXPECT_EQ(surface.ColumnCount(), 2u);
    ExpectPointNear(surface.ControlPoint(1, 1), net[1][1]);
}

TEST(BezierSurface, PlanarPatchHasConstantUnitNormal)
{
    const BpxBezierSurface surface(MakeBilinearNet());

    const BpxVector3d expected(0.0, 0.0, 1.0);

    for (double u : {0.0, 0.25, 0.5, 1.0})
    {
        for (double v : {0.0, 0.3, 0.75, 1.0})
        {
            const BpxVector3d normal = surface.Normal(u, v);
            ExpectVectorNear(normal, expected, kAnalyticTol);
            EXPECT_NEAR(normal.Length(), 1.0, kAnalyticTol);
        }
    }
}

TEST(BezierSurface, DegreeTwoPatchKeepsControlCorners)
{
    const std::vector<std::vector<BpxPoint3d>> net = {
        {BpxPoint3d(0.0, 0.0, 0.0), BpxPoint3d(0.0, 2.0, 0.0),
         BpxPoint3d(0.0, 4.0, 0.0)},
        {BpxPoint3d(2.0, 0.0, 1.0), BpxPoint3d(2.0, 2.0, 1.0),
         BpxPoint3d(2.0, 4.0, 1.0)},
        {BpxPoint3d(4.0, 0.0, 0.0), BpxPoint3d(4.0, 2.0, 0.0),
         BpxPoint3d(4.0, 4.0, 0.0)},
    };

    const BpxBezierSurface surface(net);

    ExpectPointNear(surface.Value(0.0, 0.0), net[0][0]);
    ExpectPointNear(surface.Value(1.0, 0.0), net[2][0]);
    ExpectPointNear(surface.Value(0.0, 1.0), net[0][2]);
    ExpectPointNear(surface.Value(1.0, 1.0), net[2][2]);

    const BpxVector3d normal = surface.Normal(0.5, 0.5);
    EXPECT_NEAR(normal.Length(), 1.0, kAnalyticTol);
}

TEST(BezierSurface, CloneIsIndependent)
{
    const BpxBezierSurface surface(MakeBilinearNet());

    BpxHandle<BpxSurface3d> copy = surface.Clone();

    ASSERT_NE(copy, nullptr);
    EXPECT_NE(copy.Get(), static_cast<const BpxSurface3d*>(&surface));
    EXPECT_NE(dynamic_cast<const BpxBezierSurface*>(copy.Get()), nullptr);

    ExpectPointNear(copy->Value(0.25, 0.75), surface.Value(0.25, 0.75));
    ExpectVectorNear(copy->Normal(0.25, 0.75), surface.Normal(0.25, 0.75));
}

TEST(BezierSurface, RejectsInvalidControlNets)
{
    const BpxPoint3d p(0.0, 0.0, 0.0);

    EXPECT_THROW(BpxBezierSurface({}), std::invalid_argument);
    EXPECT_THROW(BpxBezierSurface({{p, p}}), std::invalid_argument);
    EXPECT_THROW(BpxBezierSurface({{p}, {p}}), std::invalid_argument);
    EXPECT_THROW(BpxBezierSurface({{p, p}, {p}}), std::invalid_argument);

    const double nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(
        BpxBezierSurface({{p, BpxPoint3d(nan, 0.0, 0.0)}, {p, p}}),
        std::invalid_argument);
}

// ------------------------------------------------------------------ NURBS

TEST(NurbsSurface, DegreeOneUnitWeightsMatchBilinearBezier)
{
    const std::vector<std::vector<BpxPoint3d>> net = MakeBilinearNet();
    const std::vector<std::vector<double>> weights = MakeUnitWeights();
    const std::vector<double> uKnots = {0.0, 0.0, 1.0, 1.0};
    const std::vector<double> vKnots = {0.0, 0.0, 1.0, 1.0};

    const BpxNurbsSurface nurbs(net, weights, uKnots, vKnots, 1, 1);
    const BpxBezierSurface bezier(net);

    for (double u : {0.0, 0.25, 0.5, 0.75, 1.0})
    {
        for (double v : {0.0, 0.25, 0.5, 0.75, 1.0})
        {
            ExpectPointNear(nurbs.Value(u, v), bezier.Value(u, v), 1e-9);
        }
    }

    // 单位权重、一次基函数：角落与 Bézier 一致
    ExpectPointNear(nurbs.Value(0.0, 0.0), net[0][0]);
    ExpectPointNear(nurbs.Value(1.0, 1.0), net[1][1]);
}

TEST(NurbsSurface, RationalQuadraticExampleHasFiniteUnitNormals)
{
    // 3 × 2 控制网 + 中间行加权 2：平面 z=0 上的有理二次参数化
    const std::vector<std::vector<BpxPoint3d>> net = {
        {BpxPoint3d(0.0, 0.0, 0.0), BpxPoint3d(0.0, 1.0, 0.0)},
        {BpxPoint3d(1.0, 0.0, 0.0), BpxPoint3d(1.0, 1.0, 0.0)},
        {BpxPoint3d(2.0, 0.0, 0.0), BpxPoint3d(2.0, 1.0, 0.0)},
    };

    const std::vector<std::vector<double>> weights = {
        {1.0, 1.0},
        {2.0, 1.0},
        {1.0, 1.0},
    };

    const std::vector<double> uKnots = {0.0, 0.0, 0.0, 1.0, 1.0, 1.0};
    const std::vector<double> vKnots = {0.0, 0.0, 1.0, 1.0};

    const BpxNurbsSurface surface(net, weights, uKnots, vKnots, 2, 1);

    for (double u : {0.2, 0.5, 0.8})
    {
        for (double v : {0.2, 0.5, 0.8})
        {
            const BpxPoint3d point = surface.Value(u, v);
            ExpectFinite(point);
            EXPECT_NEAR(point.Z(), 0.0, kAnalyticTol);

            const BpxVector3d normal = surface.Normal(u, v);
            ExpectFinite(normal);
            EXPECT_NEAR(normal.Length(), 1.0, kFiniteDifferenceTol);

            // 平面片：法向必与 ±Z 平行
            EXPECT_NEAR(std::abs(normal.Z()), 1.0, kFiniteDifferenceTol);
        }
    }
}

TEST(NurbsSurface, CloneIsIndependent)
{
    const std::vector<std::vector<BpxPoint3d>> net = MakeBilinearNet();
    const std::vector<std::vector<double>> weights = MakeUnitWeights();
    const BpxNurbsSurface surface(
        net, weights, {0.0, 0.0, 1.0, 1.0}, {0.0, 0.0, 1.0, 1.0}, 1, 1);

    BpxHandle<BpxSurface3d> copy = surface.Clone();

    ASSERT_NE(copy, nullptr);
    EXPECT_NE(copy.Get(), static_cast<const BpxSurface3d*>(&surface));
    EXPECT_NE(dynamic_cast<const BpxNurbsSurface*>(copy.Get()), nullptr);

    ExpectPointNear(copy->Value(0.3, 0.6), surface.Value(0.3, 0.6));
    ExpectVectorNear(
        copy->Normal(0.3, 0.6),
        surface.Normal(0.3, 0.6),
        kFiniteDifferenceTol);
}

TEST(NurbsSurface, RejectsInvalidInput)
{
    const std::vector<std::vector<BpxPoint3d>> net = MakeBilinearNet();
    const std::vector<double> uKnots = {0.0, 0.0, 1.0, 1.0};
    const std::vector<double> vKnots = {0.0, 0.0, 1.0, 1.0};

    // 权重行数不匹配
    EXPECT_THROW(
        BpxNurbsSurface(
            net, {{1.0, 1.0}}, uKnots, vKnots, 1, 1),
        std::invalid_argument);

    // 权重非正
    EXPECT_THROW(
        BpxNurbsSurface(
            net, {{1.0, 0.0}, {1.0, 1.0}}, uKnots, vKnots, 1, 1),
        std::invalid_argument);

    // 节点向量长度错误
    EXPECT_THROW(
        BpxNurbsSurface(
            net, MakeUnitWeights(), {0.0, 1.0}, vKnots, 1, 1),
        std::invalid_argument);

    // 次数不小于控制点数
    EXPECT_THROW(
        BpxNurbsSurface(
            net, MakeUnitWeights(), uKnots, vKnots, 2, 1),
        std::invalid_argument);
}

TEST(BezierSurface, ProjectRoundTripsGridAndRejectsOffSurface)
{
    const BpxBezierSurface surface(MakeBicubicNet());

    for (int i = 0; i <= 4; ++i)
    {
        const double u = static_cast<double>(i) / 4.0;

        for (int j = 0; j <= 4; ++j)
        {
            const double v = static_cast<double>(j) / 4.0;
            const BpxPoint3d point = surface.Value(u, v);

            double projectedU = -1.0;
            double projectedV = -1.0;

            ASSERT_TRUE(surface.Project(point, projectedU, projectedV))
                << "u=" << u << ", v=" << v;

            EXPECT_NEAR(projectedU, u, 1e-5);
            EXPECT_NEAR(projectedV, v, 1e-5);
        }
    }

    const BpxPoint3d center = surface.Value(0.5, 0.5);
    const BpxVector3d normal = surface.Normal(0.5, 0.5);
    const BpxPoint3d offSurface(
        center.X() + 0.5 * normal.X(),
        center.Y() + 0.5 * normal.Y(),
        center.Z() + 0.5 * normal.Z());

    double u = 0.0;
    double v = 0.0;
    EXPECT_FALSE(surface.Project(offSurface, u, v));
}

TEST(NurbsSurface, ProjectRoundTripsBilinearAndRationalQuadratic)
{
    const std::vector<std::vector<BpxPoint3d>> bilinearNet =
        MakeBilinearNet();
    const BpxNurbsSurface bilinear(
        bilinearNet,
        MakeUnitWeights(),
        {0.0, 0.0, 1.0, 1.0},
        {0.0, 0.0, 1.0, 1.0},
        1,
        1);

    for (int i = 0; i <= 4; ++i)
    {
        const double u = static_cast<double>(i) / 4.0;

        for (int j = 0; j <= 4; ++j)
        {
            const double v = static_cast<double>(j) / 4.0;
            const BpxPoint3d point = bilinear.Value(u, v);

            double projectedU = -1.0;
            double projectedV = -1.0;

            ASSERT_TRUE(bilinear.Project(point, projectedU, projectedV));
            EXPECT_NEAR(projectedU, u, 1e-5);
            EXPECT_NEAR(projectedV, v, 1e-5);
        }
    }

    // 有理二次：中心权重 2，验证非单位权重下也能反算。
    const std::vector<std::vector<BpxPoint3d>> rationalNet = {
        {BpxPoint3d(0.0, 0.0, 0.0), BpxPoint3d(0.0, 1.0, 0.2),
         BpxPoint3d(0.0, 2.0, 0.0)},
        {BpxPoint3d(1.0, 0.0, 0.2), BpxPoint3d(1.0, 1.0, 1.0),
         BpxPoint3d(1.0, 2.0, 0.2)},
        {BpxPoint3d(2.0, 0.0, 0.0), BpxPoint3d(2.0, 1.0, 0.2),
         BpxPoint3d(2.0, 2.0, 0.0)},
    };
    const std::vector<std::vector<double>> rationalWeights = {
        {1.0, 1.0, 1.0},
        {1.0, 2.0, 1.0},
        {1.0, 1.0, 1.0},
    };
    const BpxNurbsSurface rational(
        rationalNet,
        rationalWeights,
        {0.0, 0.0, 0.0, 1.0, 1.0, 1.0},
        {0.0, 0.0, 0.0, 1.0, 1.0, 1.0},
        2,
        2);

    for (int i = 0; i <= 4; ++i)
    {
        const double u = static_cast<double>(i) / 4.0;

        for (int j = 0; j <= 4; ++j)
        {
            const double v = static_cast<double>(j) / 4.0;
            const BpxPoint3d point = rational.Value(u, v);

            double projectedU = -1.0;
            double projectedV = -1.0;

            ASSERT_TRUE(rational.Project(point, projectedU, projectedV));
            EXPECT_NEAR(projectedU, u, 1e-5);
            EXPECT_NEAR(projectedV, v, 1e-5);
            EXPECT_GE(projectedU, 0.0);
            EXPECT_LE(projectedU, 1.0);
            EXPECT_GE(projectedV, 0.0);
            EXPECT_LE(projectedV, 1.0);
        }
    }

    const BpxPoint3d center = rational.Value(0.5, 0.5);
    const BpxVector3d normal = rational.Normal(0.5, 0.5);
    const BpxPoint3d offSurface(
        center.X() + 0.5 * normal.X(),
        center.Y() + 0.5 * normal.Y(),
        center.Z() + 0.5 * normal.Z());

    double u = 0.0;
    double v = 0.0;
    EXPECT_FALSE(rational.Project(offSurface, u, v));

    // 非单位节点域：Project 的种子与结果都必须夹在 [0,2]² 内。
    const BpxNurbsSurface wideDomain(
        bilinearNet,
        MakeUnitWeights(),
        {0.0, 0.0, 2.0, 2.0},
        {0.0, 0.0, 2.0, 2.0},
        1,
        1);

    double wideU = -1.0;
    double wideV = -1.0;

    ASSERT_TRUE(wideDomain.Project(
        wideDomain.Value(1.5, 0.5), wideU, wideV));
    EXPECT_NEAR(wideU, 1.5, 1e-5);
    EXPECT_NEAR(wideV, 0.5, 1e-5);
    EXPECT_GE(wideU, 0.0);
    EXPECT_LE(wideU, 2.0);
    EXPECT_GE(wideV, 0.0);
    EXPECT_LE(wideV, 2.0);
}

// ---------------------------------------------------------- 圆柱 / 球 / 圆环

TEST(CylinderSurface, PointsLieAtRadiusAndAxialCoordinate)
{
    const BpxPoint3d origin(1.0, -2.0, 3.0);
    const BpxVector3d axis(0.0, 1.0, 0.0);
    const double radius = 2.0;

    const BpxCylinderSurface cylinder(origin, axis, radius);

    for (double u : {0.0, 0.7, 2.5})
    {
        for (double v : {-1.0, 0.0, 3.0})
        {
            const BpxPoint3d point = cylinder.Value(u, v);

            const BpxPoint3d axisPoint(
                origin.X() + axis.X() * v,
                origin.Y() + axis.Y() * v,
                origin.Z() + axis.Z() * v);

            const BpxVector3d radial = VectorBetween(axisPoint, point);

            EXPECT_NEAR(radial.Length(), radius, kAnalyticTol);
            EXPECT_NEAR(Dot(radial, axis), 0.0, kAnalyticTol);
        }
    }
}

TEST(CylinderSurface, NormalIsOutwardUnitRadial)
{
    const BpxPoint3d origin(1.0, -2.0, 3.0);
    const BpxVector3d axis(0.0, 1.0, 0.0);
    const double radius = 2.0;

    const BpxCylinderSurface cylinder(origin, axis, radius);

    for (double u : {0.0, 1.1, 4.0})
    {
        const double v = 0.5;

        const BpxPoint3d point = cylinder.Value(u, v);
        const BpxPoint3d axisPoint(
            origin.X(), origin.Y() + v, origin.Z());

        const BpxVector3d radial = VectorBetween(axisPoint, point);
        const BpxVector3d expected = radial * (1.0 / radius);

        const BpxVector3d normal = cylinder.Normal(u, v);

        ExpectVectorNear(normal, expected, kAnalyticTol);
        EXPECT_NEAR(normal.Length(), 1.0, kAnalyticTol);
    }
}

TEST(CylinderSurface, IsPeriodicInUAndClones)
{
    const BpxCylinderSurface cylinder(
        BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(0.0, 0.0, 1.0), 3.0);

    ExpectPointNear(
        cylinder.Value(0.4, 1.5),
        cylinder.Value(0.4 + 2.0 * kPi, 1.5));

    BpxHandle<BpxSurface3d> copy = cylinder.Clone();
    ASSERT_NE(copy, nullptr);
    EXPECT_NE(copy.Get(), static_cast<const BpxSurface3d*>(&cylinder));
    EXPECT_NE(dynamic_cast<const BpxCylinderSurface*>(copy.Get()), nullptr);
    ExpectPointNear(copy->Value(0.4, 1.5), cylinder.Value(0.4, 1.5));
    ExpectVectorNear(copy->Normal(0.4, 1.5), cylinder.Normal(0.4, 1.5));
}

TEST(SphereSurface, SamplesMatchParametrizationAndRadius)
{
    const BpxPoint3d center(1.0, -2.0, 3.0);
    const double radius = 4.0;

    const BpxSphereSurface sphere(center, radius);

    for (double u : {0.0, 0.8, 3.0})
    {
        for (double v : {0.0, kPi * 0.5, kPi})
        {
            const BpxPoint3d point = sphere.Value(u, v);

            const BpxPoint3d expected(
                center.X() + radius * std::sin(v) * std::cos(u),
                center.Y() + radius * std::sin(v) * std::sin(u),
                center.Z() + radius * std::cos(v));

            ExpectPointNear(point, expected);
            EXPECT_NEAR(point.Distance2(center), radius, kAnalyticTol);
        }
    }
}

TEST(SphereSurface, NormalIsUnitOutward)
{
    const BpxPoint3d center(1.0, -2.0, 3.0);
    const double radius = 4.0;

    const BpxSphereSurface sphere(center, radius);

    for (double u : {0.0, 1.3, 5.0})
    {
        for (double v : {0.2, kPi * 0.5, 2.5})
        {
            const BpxPoint3d point = sphere.Value(u, v);
            const BpxVector3d radial =
                VectorBetween(center, point) * (1.0 / radius);

            const BpxVector3d normal = sphere.Normal(u, v);

            ExpectVectorNear(normal, radial);
            EXPECT_NEAR(normal.Length(), 1.0, kAnalyticTol);
        }
    }
}

TEST(TorusSurface, SamplesSatisfyTubeRadiusInvariant)
{
    const BpxPoint3d center(0.0, 0.0, 0.0);
    const BpxVector3d axis(0.0, 0.0, 1.0);
    const double majorRadius = 5.0;
    const double minorRadius = 1.0;

    const BpxTorusSurface torus(center, axis, majorRadius, minorRadius);

    for (double u : {0.0, 0.7, 2.2})
    {
        for (double v : {0.0, 1.2, kPi})
        {
            const BpxPoint3d point = torus.Value(u, v);

            const double radialDistance = std::sqrt(
                point.X() * point.X() + point.Y() * point.Y());

            const double tubeX = radialDistance - majorRadius;

            EXPECT_NEAR(
                std::sqrt(tubeX * tubeX + point.Z() * point.Z()),
                minorRadius,
                1e-9);
        }
    }

    // 外侧赤道 / 内侧赤道 / 管顶
    const BpxPoint3d outer = torus.Value(0.0, 0.0);
    EXPECT_NEAR(
        std::sqrt(outer.X() * outer.X() + outer.Y() * outer.Y()),
        majorRadius + minorRadius,
        kAnalyticTol);

    const BpxPoint3d inner = torus.Value(0.0, kPi);
    EXPECT_NEAR(
        std::sqrt(inner.X() * inner.X() + inner.Y() * inner.Y()),
        majorRadius - minorRadius,
        kAnalyticTol);

    const BpxPoint3d top = torus.Value(0.0, kPi * 0.5);
    EXPECT_NEAR(top.Z(), minorRadius, kAnalyticTol);
}

TEST(TorusSurface, NormalIsUnitAndFollowsTubeDirection)
{
    const BpxTorusSurface torus(
        BpxPoint3d(0.0, 0.0, 0.0),
        BpxVector3d(0.0, 0.0, 1.0),
        5.0,
        1.0);

    for (double u : {0.0, 0.9, 2.6})
    {
        for (double v : {0.0, 1.1, kPi})
        {
            const BpxPoint3d point = torus.Value(u, v);
            const BpxVector3d normal = torus.Normal(u, v);

            ExpectFinite(normal);
            EXPECT_NEAR(normal.Length(), 1.0, kAnalyticTol);

            // 法向应背离管中心线：与 (point - tubeCenter) 同向
            const double radialDistance = std::sqrt(
                point.X() * point.X() + point.Y() * point.Y());
            const BpxVector3d radial(
                point.X() / radialDistance,
                point.Y() / radialDistance,
                0.0);
            const BpxVector3d tubeDirection(
                radial.X() * std::cos(v),
                radial.Y() * std::cos(v),
                std::sin(v));

            ExpectVectorNear(normal, tubeDirection, 1e-9);
        }
    }
}

TEST(TorusSurface, ClonesIndependently)
{
    const BpxTorusSurface torus(
        BpxPoint3d(1.0, 2.0, 3.0),
        BpxVector3d(1.0, 1.0, 0.0),
        4.0,
        0.5);

    BpxHandle<BpxSurface3d> copy = torus.Clone();
    ASSERT_NE(copy, nullptr);
    EXPECT_NE(copy.Get(), static_cast<const BpxSurface3d*>(&torus));
    EXPECT_NE(dynamic_cast<const BpxTorusSurface*>(copy.Get()), nullptr);
    ExpectPointNear(copy->Value(0.6, 1.4), torus.Value(0.6, 1.4));
    ExpectVectorNear(copy->Normal(0.6, 1.4), torus.Normal(0.6, 1.4));
}

// ------------------------------------------------------------ 旋转曲面

TEST(RevolutionSurface, LineParallelToAxisProducesCylinder)
{
    const BpxLine3d profile(
        BpxPoint3d(1.0, 0.0, 0.0),
        BpxVector3d(0.0, 0.0, 1.0));

    const BpxRevolutionSurface surface(
        profile,
        BpxPoint3d(0.0, 0.0, 0.0),
        BpxVector3d(0.0, 0.0, 1.0));

    for (double u : {0.0, 0.5, 1.0})
    {
        for (double v : {0.0, 0.6, 3.0})
        {
            const BpxPoint3d point = surface.Value(u, v);

            const BpxPoint3d expected(
                std::cos(v), std::sin(v), u);

            ExpectPointNear(point, expected);
        }
    }
}

TEST(RevolutionSurface, NormalIsFiniteUnitAndPerpendicularToAxis)
{
    const BpxLine3d profile(
        BpxPoint3d(1.0, 0.0, 0.0),
        BpxVector3d(0.0, 0.0, 1.0));

    const BpxRevolutionSurface surface(
        profile,
        BpxPoint3d(0.0, 0.0, 0.0),
        BpxVector3d(0.0, 0.0, 1.0));

    for (double u : {0.2, 0.5, 0.9})
    {
        for (double v : {0.3, 1.2, 4.0})
        {
            const BpxVector3d normal = surface.Normal(u, v);

            ExpectFinite(normal);
            EXPECT_NEAR(normal.Length(), 1.0, kFiniteDifferenceTol);

            // 圆柱面的法向没有轴向分量
            EXPECT_NEAR(normal.Z(), 0.0, kFiniteDifferenceTol);

            const BpxVector3d radial(
                std::cos(v), std::sin(v), 0.0);
            EXPECT_NEAR(
                std::abs(Dot(normal, radial)),
                1.0,
                kFiniteDifferenceTol);
        }
    }
}

TEST(RevolutionSurface, CloneIsIndependentOfSourceCurve)
{
    BpxHandle<BpxSurface3d> copy;

    {
        const BpxLine3d profile(
            BpxPoint3d(2.0, 0.0, 0.0),
            BpxVector3d(0.0, 0.0, 1.0));

        const BpxRevolutionSurface surface(
            profile,
            BpxPoint3d(0.0, 0.0, 0.0),
            BpxVector3d(0.0, 0.0, 1.0));

        copy = surface.Clone();

        ASSERT_NE(copy, nullptr);
        EXPECT_NE(copy.Get(), static_cast<const BpxSurface3d*>(&surface));
        EXPECT_NE(
            dynamic_cast<const BpxRevolutionSurface*>(copy.Get()), nullptr);
        EXPECT_NEAR(copy->Normal(0.4, 1.0).Length(), 1.0,
                    kFiniteDifferenceTol);
    }

    // 源曲线与源曲面都已销毁，副本仍可求值
    ExpectPointNear(
        copy->Value(0.5, 0.0),
        BpxPoint3d(2.0, 0.0, 0.5));
}

TEST(RevolutionSurface, RejectsInvalidAxis)
{
    const BpxLine3d profile(
        BpxPoint3d(1.0, 0.0, 0.0),
        BpxVector3d(0.0, 0.0, 1.0));

    EXPECT_THROW(
        BpxRevolutionSurface(
            profile,
            BpxPoint3d(0.0, 0.0, 0.0),
            BpxVector3d(0.0, 0.0, 0.0)),
        std::invalid_argument);
}

// -------------------------------------------------------- 构造校验与类型约束

TEST(AdvancedSurfaceConstruction, RejectsInvalidAnalyticParameters)
{
    const BpxPoint3d origin(0.0, 0.0, 0.0);
    const BpxVector3d z(0.0, 0.0, 1.0);

    EXPECT_THROW(
        BpxCylinderSurface(origin, z, 0.0), std::invalid_argument);
    EXPECT_THROW(
        BpxCylinderSurface(origin, z, -1.0), std::invalid_argument);
    EXPECT_THROW(
        BpxCylinderSurface(origin, BpxVector3d(0.0, 0.0, 0.0), 1.0),
        std::invalid_argument);

    EXPECT_THROW(
        BpxSphereSurface(origin, 0.0), std::invalid_argument);
    EXPECT_THROW(
        BpxSphereSurface(origin, -2.0), std::invalid_argument);

    EXPECT_THROW(
        BpxTorusSurface(origin, z, 0.0, 1.0), std::invalid_argument);
    EXPECT_THROW(
        BpxTorusSurface(origin, z, 5.0, 0.0), std::invalid_argument);
    EXPECT_THROW(
        BpxTorusSurface(origin, BpxVector3d(0.0, 0.0, 0.0), 5.0, 1.0),
        std::invalid_argument);
}

static_assert(std::has_virtual_destructor<BpxSurface3d>::value,
              "BpxSurface3d 必须有虚析构");
static_assert(std::is_abstract<BpxSurface3d>::value,
              "BpxSurface3d 是纯虚接口");

static_assert(std::is_final<BpxBezierSurface>::value,
              "BpxBezierSurface 必须为 final");
static_assert(std::is_final<BpxNurbsSurface>::value,
              "BpxNurbsSurface 必须为 final");
static_assert(std::is_final<BpxCylinderSurface>::value,
              "BpxCylinderSurface 必须为 final");
static_assert(std::is_final<BpxSphereSurface>::value,
              "BpxSphereSurface 必须为 final");
static_assert(std::is_final<BpxTorusSurface>::value,
              "BpxTorusSurface 必须为 final");
static_assert(std::is_final<BpxRevolutionSurface>::value,
              "BpxRevolutionSurface 必须为 final");

static_assert(std::is_copy_constructible<BpxBezierSurface>::value,
              "Clone 依赖拷贝构造");
static_assert(std::is_copy_constructible<BpxNurbsSurface>::value,
              "Clone 依赖拷贝构造");
static_assert(std::is_copy_constructible<BpxCylinderSurface>::value,
              "Clone 依赖拷贝构造");
static_assert(std::is_copy_constructible<BpxSphereSurface>::value,
              "Clone 依赖拷贝构造");
static_assert(std::is_copy_constructible<BpxTorusSurface>::value,
              "Clone 依赖拷贝构造");
static_assert(std::is_copy_constructible<BpxRevolutionSurface>::value,
              "Clone 依赖拷贝构造");

TEST(AdvancedSurfaceTypes, CloneReturnTypeIsStable)
{
    const BpxSphereSurface sphere(BpxPoint3d(0.0, 0.0, 0.0), 1.0);

    static_assert(
        std::is_same<decltype(sphere.Clone()),
                     BpxHandle<BpxSurface3d>>::value,
        "Clone 必须返回 BpxHandle<BpxSurface3d>");

    static_assert(
        std::is_same<decltype(sphere.Value(0.0, 0.0)), BpxPoint3d>::value,
        "Value 必须返回 BpxPoint3d 值");
    static_assert(
        std::is_same<decltype(sphere.Normal(0.0, 0.0)), BpxVector3d>::value,
        "Normal 必须返回 BpxVector3d 值");
}
