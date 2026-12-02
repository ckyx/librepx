/**
 * @file  test_BpxCurve2d.cpp
 * @brief 二维参数几何（pcurve）基础用例
 */
#include "BpxCircle2d.h"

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
#include "BpxLine2d.h"
#include "BpxNurbsCurve2d.h"
#include "BpxPoint2d.h"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>

// C2D-01 二维点距离
TEST(BpxPoint2d, Distance)
{
    const BpxPoint2d a(0.0, 0.0);
    const BpxPoint2d b(3.0, 4.0);

    EXPECT_DOUBLE_EQ(a.Distance2(b), 5.0);
    EXPECT_DOUBLE_EQ(a.Distance2(a), 0.0);
    EXPECT_EQ(a.U(), 0.0);
    EXPECT_EQ(a.V(), 0.0);
}

// C2D-02 参数直线
TEST(BpxLine2d, EvaluatesAndClones)
{
    BpxLine2d line(BpxPoint2d(1.0, 2.0), 3.0, -1.0);

    EXPECT_DOUBLE_EQ(line.Value(0.0).U(), 1.0);
    EXPECT_DOUBLE_EQ(line.Value(0.0).V(), 2.0);
    EXPECT_DOUBLE_EQ(line.Value(2.0).U(), 7.0);
    EXPECT_DOUBLE_EQ(line.Value(2.0).V(), 0.0);

    BpxHandle<BpxCurve2d> clone = line.Clone();
    ASSERT_FALSE(clone.IsNull());
    EXPECT_DOUBLE_EQ(clone->Value(2.0).U(), 7.0);
}

// C2D-03 参数直线拒绝零方向
TEST(BpxLine2d, RejectsZeroDirection)
{
    EXPECT_THROW(BpxLine2d(BpxPoint2d(0.0, 0.0), 0.0, 0.0),
                 std::invalid_argument);
}

// C2D-04 参数圆
TEST(BpxCircle2d, EvaluatesCardinalPoints)
{
    BpxCircle2d circle(BpxPoint2d(5.0, -2.0), 3.0);

    const BpxPoint2d atZero = circle.Value(0.0);
    EXPECT_DOUBLE_EQ(atZero.U(), 8.0);
    EXPECT_DOUBLE_EQ(atZero.V(), -2.0);

    const BpxPoint2d atHalfPi = circle.Value(3.141592653589793 / 2.0);
    EXPECT_NEAR(atHalfPi.U(), 5.0, 1e-12);
    EXPECT_NEAR(atHalfPi.V(), 1.0, 1e-12);

    const BpxPoint2d atPi = circle.Value(3.141592653589793);
    EXPECT_NEAR(atPi.U(), 2.0, 1e-12);
    EXPECT_NEAR(atPi.V(), -2.0, 1e-12);
}

// C2D-05 参数圆拒绝非法半径
TEST(BpxCircle2d, RejectsInvalidRadius)
{
    EXPECT_THROW(BpxCircle2d(BpxPoint2d(0.0, 0.0), 0.0),
                 std::invalid_argument);
    EXPECT_THROW(BpxCircle2d(BpxPoint2d(0.0, 0.0), -1.0),
                 std::invalid_argument);
}

// C2D-06 参考角把参数 0 旋转到给定方向
TEST(BpxCircle2d, ReferenceAngleRotatesParameterZero)
{
    const double halfPi = 3.141592653589793 / 2.0;
    BpxCircle2d circle(BpxPoint2d(1.0, 1.0), 2.0, halfPi);

    EXPECT_DOUBLE_EQ(circle.ReferenceAngle(), halfPi);

    const BpxPoint2d atZero = circle.Value(0.0);
    EXPECT_NEAR(atZero.U(), 1.0, 1e-12);
    EXPECT_NEAR(atZero.V(), 3.0, 1e-12);

    const BpxPoint2d atHalfPi = circle.Value(halfPi);
    EXPECT_NEAR(atHalfPi.U(), -1.0, 1e-12);
    EXPECT_NEAR(atHalfPi.V(), 1.0, 1e-12);

    BpxCircle2d clockwise(
        BpxPoint2d(1.0, 1.0), 2.0, halfPi, true);
    EXPECT_TRUE(clockwise.IsClockwise());
    const BpxPoint2d cwAtHalfPi = clockwise.Value(halfPi);
    EXPECT_NEAR(cwAtHalfPi.U(), 3.0, 1e-12);
    EXPECT_NEAR(cwAtHalfPi.V(), 1.0, 1e-12);

    EXPECT_THROW(
        BpxCircle2d(BpxPoint2d(0.0, 0.0), 1.0,
                    std::numeric_limits<double>::infinity()),
        std::invalid_argument);
}

// C2D-07 二维 NURBS：直线退化、有理权重与参数域
TEST(BpxNurbsCurve2d, EvaluatesLinearAndRational)
{
    BpxNurbsCurve2d linear(
        {BpxPoint2d(0.0, 0.0), BpxPoint2d(10.0, 0.0)},
        {1.0, 1.0},
        {0.0, 0.0, 1.0, 1.0},
        1);

    EXPECT_EQ(linear.Degree(), 1u);
    EXPECT_EQ(linear.ControlPointCount(), 2u);
    EXPECT_DOUBLE_EQ(linear.FirstParameter(), 0.0);
    EXPECT_DOUBLE_EQ(linear.LastParameter(), 1.0);
    EXPECT_DOUBLE_EQ(linear.Value(0.0).U(), 0.0);
    EXPECT_DOUBLE_EQ(linear.Value(0.5).U(), 5.0);
    EXPECT_DOUBLE_EQ(linear.Value(1.0).U(), 10.0);

    BpxNurbsCurve2d rational(
        {BpxPoint2d(0.0, 0.0), BpxPoint2d(10.0, 0.0)},
        {1.0, 2.0},
        {0.0, 0.0, 1.0, 1.0},
        1);

    const BpxPoint2d middle = rational.Value(0.5);
    EXPECT_NEAR(middle.U(), 20.0 / 3.0, 1e-12);
    EXPECT_DOUBLE_EQ(middle.V(), 0.0);

    BpxHandle<BpxCurve2d> clone = rational.Clone();
    ASSERT_FALSE(clone.IsNull());
    EXPECT_NEAR(clone->Value(0.5).U(), 20.0 / 3.0, 1e-12);
}

// C2D-08 二维 NURBS 非法输入
TEST(BpxNurbsCurve2d, RejectsInvalidInput)
{
    EXPECT_THROW(
        BpxNurbsCurve2d({BpxPoint2d(0.0, 0.0)}, {1.0},
                        {0.0, 0.0}, 1),
        std::invalid_argument);
    EXPECT_THROW(
        BpxNurbsCurve2d({BpxPoint2d(0.0, 0.0), BpxPoint2d(1.0, 0.0)},
                        {1.0, -1.0}, {0.0, 0.0, 1.0, 1.0}, 1),
        std::invalid_argument);
    EXPECT_THROW(
        BpxNurbsCurve2d({BpxPoint2d(0.0, 0.0), BpxPoint2d(1.0, 0.0)},
                        {1.0, 1.0}, {0.0, 5.0, 3.0, 1.0}, 1),
        std::invalid_argument);
}
