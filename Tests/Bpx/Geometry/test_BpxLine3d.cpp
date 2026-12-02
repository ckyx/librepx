/**
 * @file  test_BpxLine3d.cpp
 * @brief BpxLine3d 单元测试（用例编号 LD-xx）
 *
 * 覆盖目标：P(t) = O + t·D 的参数化性质、零方向拒绝、起点/方向可达、
 * Clone 深拷贝独立性、重复求值无状态、极端参数与精度。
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

#include "BpxLine3d.h"
#include "BpxPoint3d.h"
#include "BpxVector3d.h"

#include <cmath>
#include <memory>
#include <stdexcept>

namespace
{
constexpr double kTol = 1e-12;

void ExpectPointNear(const BpxPoint3d& actual, double x, double y, double z,
                     double tol = kTol)
{
    EXPECT_NEAR(actual.X(), x, tol) << "X 分量不符";
    EXPECT_NEAR(actual.Y(), y, tol) << "Y 分量不符";
    EXPECT_NEAR(actual.Z(), z, tol) << "Z 分量不符";
}
}  // namespace

// --------------------------------------------------------------- 参数化求值
// LD-01 t = 0 返回起点
TEST(Line3dEvaluation, OriginAtZeroParameter)
{
    BpxLine3d line(BpxPoint3d(1.0, 2.0, 3.0), BpxVector3d(1.0, 0.0, 0.0));

    ExpectPointNear(line.Value(0.0), 1.0, 2.0, 3.0);
}

// LD-02 t = 1 返回 起点 + 方向
TEST(Line3dEvaluation, ReachesEndpointAtUnitParameter)
{
    BpxLine3d line(BpxPoint3d(1.0, 2.0, 3.0), BpxVector3d(2.0, -1.0, 0.5));

    ExpectPointNear(line.Value(1.0), 3.0, 1.0, 3.5);
}

// LD-03 正向参数线性缩放
TEST(Line3dEvaluation, ScalesAlongDirection)
{
    BpxLine3d line(BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(3.0, 4.0, 0.0));

    ExpectPointNear(line.Value(2.0), 6.0, 8.0, 0.0);
    ExpectPointNear(line.Value(0.5), 1.5, 2.0, 0.0);
}

// LD-04 负参数反向延长（无限直线语义）
TEST(Line3dEvaluation, ExtendsBackwardsForNegativeParameter)
{
    BpxLine3d line(BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(1.0, 1.0, 1.0));

    ExpectPointNear(line.Value(-1.0), -1.0, -1.0, -1.0);
    ExpectPointNear(line.Value(-2.5), -2.5, -2.5, -2.5);
}

// LD-05 零方向必须拒绝（这是本库少数会抛异常的构造）
TEST(Line3dConstruction, RejectsZeroDirection)
{
    EXPECT_THROW(BpxLine3d(BpxPoint3d(1.0, 1.0, 1.0), BpxVector3d(0.0, 0.0, 0.0)),
                 std::invalid_argument);
    EXPECT_THROW(BpxLine3d(BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(-0.0, -0.0, -0.0)),
                 std::invalid_argument);
}

// LD-06 极小但非零方向合法（亚微米方向向量）
TEST(Line3dConstruction, AcceptsTinyNonZeroDirection)
{
    EXPECT_NO_THROW(
        BpxLine3d(BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(1e-9, 0.0, 0.0)));
}

// --------------------------------------------------------------- 几何一致性
// LD-07 两点间距 ∝ 参数差 × 方向模长
TEST(Line3dGeometry, PointsAreAffineInParameter)
{
    BpxLine3d line(BpxPoint3d(1.0, 1.0, 1.0), BpxVector3d(1.0, 2.0, 2.0));  // |D| = 3

    EXPECT_NEAR(line.Value(0.0).Distance2(line.Value(1.0)), 3.0, kTol);
    EXPECT_NEAR(line.Value(0.0).Distance2(line.Value(2.0)), 6.0, kTol);
}

// LD-08 单步差分等于方向向量
TEST(Line3dGeometry, StepEqualsDirectionVector)
{
    const BpxVector3d direction(2.5, -1.5, 4.0);
    BpxLine3d line(BpxPoint3d(-1.0, 0.5, 2.0), direction);

    const BpxPoint3d p0 = line.Value(0.0);
    const BpxPoint3d p1 = line.Value(1.0);

    EXPECT_NEAR(p1.X() - p0.X(), direction.X(), kTol);
    EXPECT_NEAR(p1.Y() - p0.Y(), direction.Y(), kTol);
    EXPECT_NEAR(p1.Z() - p0.Z(), direction.Z(), kTol);
}

// LD-09 同一参数重复求值逐位一致（无内部状态）
TEST(Line3dEvaluation, RepeatedEvaluationIsStable)
{
    BpxLine3d line(BpxPoint3d(10.0, 20.0, 30.0), BpxVector3d(0.1, -0.2, 0.3));

    const BpxPoint3d first = line.Value(7.25);
    const BpxPoint3d second = line.Value(7.25);

    EXPECT_DOUBLE_EQ(first.X(), second.X());
    EXPECT_DOUBLE_EQ(first.Y(), second.Y());
    EXPECT_DOUBLE_EQ(first.Z(), second.Z());
}

// LD-10 亚微米参数步长精度（激光冲击路径密集采样）
TEST(Line3dGeometry, SubMicronSampling)
{
    BpxLine3d line(BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(0.0, 0.0, 1.0));

    ExpectPointNear(line.Value(1e-6), 0.0, 0.0, 1e-6, 1e-18);
    ExpectPointNear(line.Value(1e-9), 0.0, 0.0, 1e-9, 1e-18);
}

// --------------------------------------------------------------- 构造参数可达
// LD-11 起点与方向可读取（往返验证构造参数）
TEST(Line3dAccessors, ExposesConstructionParameters)
{
    const BpxPoint3d origin(2.0, -3.0, 4.5);
    const BpxVector3d direction(0.0, 1.0, -1.0);
    const BpxLine3d line(origin, direction);

    EXPECT_DOUBLE_EQ(line.Origin().X(), 2.0);
    EXPECT_DOUBLE_EQ(line.Origin().Y(), -3.0);
    EXPECT_DOUBLE_EQ(line.Origin().Z(), 4.5);
    EXPECT_DOUBLE_EQ(line.Direction().Y(), 1.0);
    EXPECT_DOUBLE_EQ(line.Direction().Z(), -1.0);
}

// --------------------------------------------------------------- 多态与克隆
// LD-12 Clone 返回等价的独立对象（修改语义上互不影响，因为不可变）
TEST(Line3dClone, ProducesEquivalentIndependentLine)
{
    BpxLine3d line(BpxPoint3d(1.0, 1.0, 1.0), BpxVector3d(2.0, 0.0, 0.0));

    BpxHandle<BpxCurve3d> clone = line.Clone();

    ASSERT_NE(clone, nullptr);
    EXPECT_NE(clone.Get(), static_cast<const BpxCurve3d*>(&line));

    ExpectPointNear(clone->Value(0.5), 2.0, 1.0, 1.0);
    ExpectPointNear(clone->Value(-1.0), -1.0, 1.0, 1.0);
}
