/**
 * @file  test_BpxPlaneSurface.cpp
 * @brief BpxPlaneSurface 与基类 BpxSurface3d 单元测试（用例编号 PS-xx）
 *
 * 覆盖目标：
 *   1. 构造不变式：零方向与平行方向被拒绝，阈值边界两侧行为符合头文件声明；
 *   2. 参数方程：S(u,v) = O + u·U + v·V，参数与弧长不等价，负参数外延；
 *   3. 法向：U × V 单位化、右手系、与参数无关、方向交换即翻转、方向非单位化不影响结果；
 *   4. 多态契约：Clone 返回独立新对象，基类虚析构可用；
 *   5. 量级：1e6 mm 量级坐标不丢精度。
 *
 * 说明：类没有暴露基点与方向访问器，因此三者全部通过 Value 与 Normal 反推验证。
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

#include "BpxPlaneSurface.h"
#include "BpxPoint3d.h"
#include "BpxSurface3d.h"
#include "BpxVector3d.h"

#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <type_traits>

namespace
{
constexpr double kTol = 1e-12;

/// 标准平面：原点为基点，U 沿 +X 长 10，V 沿 +Y 长 10，法向 +Z
struct PlaneFixture
{
    BpxPoint3d origin;
    BpxVector3d u;
    BpxVector3d v;
    BpxPlaneSurface plane;

    PlaneFixture()
        : origin(0.0, 0.0, 0.0),
          u(10.0, 0.0, 0.0),
          v(0.0, 10.0, 0.0),
          plane(origin, u, v)
    {
    }
};

/// 判断两个点逐分量近似相等
void ExpectPointNear(const BpxPoint3d& actual, const BpxPoint3d& expected, double tol = kTol)
{
    EXPECT_NEAR(actual.X(), expected.X(), tol);
    EXPECT_NEAR(actual.Y(), expected.Y(), tol);
    EXPECT_NEAR(actual.Z(), expected.Z(), tol);
}

/// 判断两个向量逐分量近似相等
void ExpectVectorNear(const BpxVector3d& actual, const BpxVector3d& expected, double tol = kTol)
{
    EXPECT_NEAR(actual.X(), expected.X(), tol);
    EXPECT_NEAR(actual.Y(), expected.Y(), tol);
    EXPECT_NEAR(actual.Z(), expected.Z(), tol);
}
}  // namespace

// --------------------------------------------------------------- 构造不变式
// PS-01 基点通过 (0,0) 求值原样读回；两个方向通过一次位移读回（类不提供 getter）
TEST(PlaneSurfaceConstruction, RecoversOriginAndDirectionsThroughValue)
{
    PlaneFixture f;

    ExpectPointNear(f.plane.Value(0.0, 0.0), f.origin);

    const BpxPoint3d alongU = f.plane.Value(1.0, 0.0);
    ExpectVectorNear(BpxVector3d(alongU.X() - f.origin.X(),
                                 alongU.Y() - f.origin.Y(),
                                 alongU.Z() - f.origin.Z()),
                     f.u);

    const BpxPoint3d alongV = f.plane.Value(0.0, 1.0);
    ExpectVectorNear(BpxVector3d(alongV.X() - f.origin.X(),
                                 alongV.Y() - f.origin.Y(),
                                 alongV.Z() - f.origin.Z()),
                     f.v);
}

// PS-02 任一方向为零向量时必然「平行」，被拒绝
TEST(PlaneSurfaceConstruction, RejectsZeroDirection)
{
    const BpxPoint3d o(0.0, 0.0, 0.0);
    const BpxVector3d zero(0.0, 0.0, 0.0);
    const BpxVector3d x(1.0, 0.0, 0.0);

    EXPECT_THROW(BpxPlaneSurface(o, zero, x), std::invalid_argument);
    EXPECT_THROW(BpxPlaneSurface(o, x, zero), std::invalid_argument);
    EXPECT_THROW(BpxPlaneSurface(o, zero, zero), std::invalid_argument);
}

// PS-03 同向平行、反向平行、以及小于阈值的近平行都被拒绝
TEST(PlaneSurfaceConstruction, RejectsParallelAndNearParallelDirections)
{
    const BpxPoint3d o(0.0, 0.0, 0.0);
    const BpxVector3d x(1.0, 0.0, 0.0);

    EXPECT_THROW(BpxPlaneSurface(o, x, BpxVector3d(2.0, 0.0, 0.0)),
                 std::invalid_argument);            // 同向
    EXPECT_THROW(BpxPlaneSurface(o, x, BpxVector3d(-1.0, 0.0, 0.0)),
                 std::invalid_argument);            // 反向
    EXPECT_THROW(BpxPlaneSurface(o, x, BpxVector3d(1.0, 1e-13, 0.0)),
                 std::invalid_argument);            // |U×V| = 1e-13，低于阈值
}

// PS-04 阈值正上方：|U×V| = 5e-12 可构造，法向仍被单位化
TEST(PlaneSurfaceConstruction, AcceptsDirectionsJustAboveThreshold)
{
    const BpxPoint3d o(0.0, 0.0, 0.0);
    const BpxVector3d x(1.0, 0.0, 0.0);
    const BpxVector3d slight(1.0, 5e-12, 0.0);

    EXPECT_NO_THROW(BpxPlaneSurface(o, x, slight));

    const BpxPlaneSurface plane(o, x, slight);
    ExpectVectorNear(plane.Normal(0.0, 0.0), BpxVector3d(0.0, 0.0, 1.0));
}

// PS-05 明显斜交的方向正常构造
TEST(PlaneSurfaceConstruction, AcceptsSkewDirections)
{
    const BpxPoint3d o(0.0, 0.0, 0.0);

    EXPECT_NO_THROW(BpxPlaneSurface(o, BpxVector3d(1.0, 0.0, 0.0), BpxVector3d(1.0, 1.0, 0.0)));
    EXPECT_NO_THROW(BpxPlaneSurface(o, BpxVector3d(0.0, 1.0, 0.0), BpxVector3d(0.0, 0.0, 1.0)));
}

// --------------------------------------------------------------- 参数方程
// PS-06 (0,0) 精确落在基点，不引入任何舍入偏移
TEST(PlaneSurfaceParametric, ZeroParameterIsOrigin)
{
    const BpxPoint3d o(1.5, -2.25, 3.75);
    const BpxPlaneSurface plane(o, BpxVector3d(1.0, 0.0, 0.0), BpxVector3d(0.0, 1.0, 0.0));

    const BpxPoint3d p = plane.Value(0.0, 0.0);

    EXPECT_DOUBLE_EQ(p.X(), 1.5);
    EXPECT_DOUBLE_EQ(p.Y(), -2.25);
    EXPECT_DOUBLE_EQ(p.Z(), 3.75);
}

// PS-07 对每个参数线性：S(2,3) = O + 2U + 3V
TEST(PlaneSurfaceParametric, IsLinearInParameters)
{
    const BpxPoint3d o(0.0, 0.0, 0.0);
    const BpxVector3d u(4.0, 0.0, 0.0);
    const BpxVector3d v(0.0, 5.0, 2.0);
    const BpxPlaneSurface plane(o, u, v);

    const BpxPoint3d p = plane.Value(2.0, 3.0);

    EXPECT_DOUBLE_EQ(p.X(), 8.0);    // 2 × 4
    EXPECT_DOUBLE_EQ(p.Y(), 15.0);   // 3 × 5
    EXPECT_DOUBLE_EQ(p.Z(), 6.0);    // 3 × 2
}

// PS-08 参数不等于弧长：方向模长 10 时 Value(1,0) 距基点 10 mm
TEST(PlaneSurfaceParametric, ParameterIsNotArcLength)
{
    PlaneFixture f;

    const BpxPoint3d alongU = f.plane.Value(1.0, 0.0);

    EXPECT_NEAR(f.origin.Distance2(alongU), 10.0, kTol);
    EXPECT_NEAR(f.origin.Distance2(alongU), f.u.Length(), kTol);

    // 参数取 0.5 时距离是一半，比例关系成立
    const BpxPoint3d half = f.plane.Value(0.5, 0.0);
    EXPECT_NEAR(f.origin.Distance2(half), 5.0, kTol);
}

// PS-09 两个参数同时非零时按各自方向叠加
TEST(PlaneSurfaceParametric, CombinesBothDirections)
{
    PlaneFixture f;

    const BpxPoint3d p = f.plane.Value(0.5, 0.5);

    EXPECT_DOUBLE_EQ(p.X(), 5.0);
    EXPECT_DOUBLE_EQ(p.Y(), 5.0);
    EXPECT_DOUBLE_EQ(p.Z(), 0.0);
}

// PS-10 负参数把点外延到基点的另一侧
TEST(PlaneSurfaceParametric, NegativeParametersExtendBackwards)
{
    PlaneFixture f;

    const BpxPoint3d p = f.plane.Value(-1.0, -2.0);

    EXPECT_DOUBLE_EQ(p.X(), -10.0);
    EXPECT_DOUBLE_EQ(p.Y(), -20.0);
    EXPECT_DOUBLE_EQ(p.Z(), 0.0);
}

// PS-11 1e6 mm 量级坐标下，(0,0) 仍精确等于基点
TEST(PlaneSurfaceParametric, PreservesLargeCoordinates)
{
    const BpxPoint3d o(1e6, -1e6, 5.0e5);
    const BpxPlaneSurface plane(o, BpxVector3d(10.0, 0.0, 0.0), BpxVector3d(0.0, 10.0, 0.0));

    const BpxPoint3d p = plane.Value(0.0, 0.0);

    EXPECT_DOUBLE_EQ(p.X(), 1e6);
    EXPECT_DOUBLE_EQ(p.Y(), -1e6);
    EXPECT_DOUBLE_EQ(p.Z(), 5.0e5);

    // 相对位移仍然精确：x 加 10 在 1e6 量级上可被 double 表示
    EXPECT_NEAR(plane.Value(1.0, 1.0).X(), 1e6 + 10.0, 1e-6);
}

// ------------------------------------------------------------------ 法向
// PS-12 右手系：x̂ × ŷ = ẑ，法向模长为 1
TEST(PlaneSurfaceNormal, FollowsRightHandRuleAndIsUnit)
{
    const BpxPoint3d o(0.0, 0.0, 0.0);
    const BpxPlaneSurface plane(o, BpxVector3d(1.0, 0.0, 0.0), BpxVector3d(0.0, 1.0, 0.0));

    const BpxVector3d n = plane.Normal(0.0, 0.0);

    EXPECT_NEAR(n.X(), 0.0, kTol);
    EXPECT_NEAR(n.Y(), 0.0, kTol);
    EXPECT_NEAR(n.Z(), 1.0, kTol);
    EXPECT_NEAR(n.Length(), 1.0, kTol);
}

// PS-13 法向与参数无关：任意参数返回同一个值（逐位相等）
TEST(PlaneSurfaceNormal, IndependentOfParameters)
{
    PlaneFixture f;

    const BpxVector3d atOrigin = f.plane.Normal(0.0, 0.0);
    const BpxVector3d farAway = f.plane.Normal(123.4, -56.7);
    const BpxVector3d negative = f.plane.Normal(-1e6, 1e6);

    EXPECT_DOUBLE_EQ(atOrigin.X(), farAway.X());
    EXPECT_DOUBLE_EQ(atOrigin.Y(), farAway.Y());
    EXPECT_DOUBLE_EQ(atOrigin.Z(), farAway.Z());

    EXPECT_DOUBLE_EQ(atOrigin.X(), negative.X());
    EXPECT_DOUBLE_EQ(atOrigin.Z(), negative.Z());
}

// PS-14 交换两个方向，法向翻转（右手系不对称的直接后果）
TEST(PlaneSurfaceNormal, FlipsWhenDirectionsSwap)
{
    const BpxPoint3d o(0.0, 0.0, 0.0);
    const BpxVector3d u(1.0, 0.0, 0.0);
    const BpxVector3d v(0.0, 1.0, 0.0);

    const BpxPlaneSurface forward(o, u, v);
    const BpxPlaneSurface swapped(o, v, u);

    const BpxVector3d n1 = forward.Normal(0.0, 0.0);
    const BpxVector3d n2 = swapped.Normal(0.0, 0.0);

    EXPECT_NEAR(n1.Z(), 1.0, kTol);
    EXPECT_NEAR(n2.Z(), -1.0, kTol);
    EXPECT_DOUBLE_EQ(n1.Z(), -n2.Z());
}

// PS-15 方向模长为 10 时法向仍为单位向量：结果与方向长度无关
TEST(PlaneSurfaceNormal, IgnoresDirectionMagnitude)
{
    PlaneFixture f;               // U、V 模长都是 10

    ExpectVectorNear(f.plane.Normal(0.0, 0.0), BpxVector3d(0.0, 0.0, 1.0));
    EXPECT_NEAR(f.plane.Normal(0.0, 0.0).Length(), 1.0, kTol);

    // 换成模长 1 的方向，法向不变
    const BpxPoint3d o(0.0, 0.0, 0.0);
    const BpxPlaneSurface unitPlane(o, BpxVector3d(1.0, 0.0, 0.0), BpxVector3d(0.0, 1.0, 0.0));
    ExpectVectorNear(unitPlane.Normal(0.0, 0.0), f.plane.Normal(0.0, 0.0));
}

// PS-16 斜交方向（θ = 45°）的法向模长仍为 1
TEST(PlaneSurfaceNormal, IsUnitForSkewDirections)
{
    const BpxPoint3d o(0.0, 0.0, 0.0);
    const BpxPlaneSurface plane(o, BpxVector3d(1.0, 0.0, 0.0), BpxVector3d(1.0, 1.0, 0.0));

    const BpxVector3d n = plane.Normal(0.0, 0.0);

    EXPECT_NEAR(n.Length(), 1.0, kTol);
    EXPECT_NEAR(n.X(), 0.0, kTol);
    EXPECT_NEAR(n.Y(), 0.0, kTol);
    EXPECT_NEAR(n.Z(), 1.0, kTol);
}

// --------------------------------------------------------------- 多态契约
// PS-17 Clone 返回地址不同的新对象，且几何一致
TEST(PlaneSurfaceClone, ReturnsIndependentObject)
{
    PlaneFixture f;

    BpxHandle<BpxSurface3d> copy = f.plane.Clone();

    ASSERT_NE(copy, nullptr);
    EXPECT_NE(copy.Get(), static_cast<const BpxSurface3d*>(&f.plane));
    EXPECT_NE(dynamic_cast<const BpxPlaneSurface*>(copy.Get()), nullptr);

    ExpectPointNear(copy->Value(2.0, 3.0), f.plane.Value(2.0, 3.0));
    ExpectVectorNear(copy->Normal(0.0, 0.0), f.plane.Normal(0.0, 0.0));

    // 原对象销毁后副本仍可用：所有权独立
    auto detached = f.plane.Clone();
    {
        BpxPlaneSurface temporary(f.origin, f.u, f.v);
        detached = temporary.Clone();
    }
    ExpectPointNear(detached->Value(0.0, 0.0), f.origin);
}

// PS-18 通过基类指针/引用使用，虚分派正确；虚析构支持多态删除
TEST(PlaneSurfacePolymorphism, WorksThroughBaseInterface)
{
    const BpxPoint3d o(0.0, 0.0, 5.0);
    BpxHandle<BpxSurface3d> base =
        BpxMakeHandle<BpxPlaneSurface>(o, BpxVector3d(1.0, 0.0, 0.0), BpxVector3d(0.0, 1.0, 0.0));

    ExpectPointNear(base->Value(1.0, 2.0), BpxPoint3d(1.0, 2.0, 5.0));
    ExpectVectorNear(base->Normal(1.0, 2.0), BpxVector3d(0.0, 0.0, 1.0));

    // 多态删除：基类虚析构必须生效，否则 MakeSurface 会泄漏或未定义行为
    EXPECT_NO_THROW(base.Reset());
}

// --------------------------------------------------------------- 类型约束
// PS-19 基类具备虚析构，平面为 final；平面自身可拷贝（Clone 依赖拷贝构造）
static_assert(std::has_virtual_destructor<BpxSurface3d>::value,
              "BpxSurface3d 必须有虚析构，否则通过基类指针删除是未定义行为");
static_assert(std::is_final<BpxPlaneSurface>::value,
              "BpxPlaneSurface 声明为 final，不应再有派生类");
static_assert(std::is_copy_constructible<BpxPlaneSurface>::value,
              "BpxPlaneSurface 必须可拷贝构造，Clone 依赖它");
static_assert(std::is_abstract<BpxSurface3d>::value,
              "BpxSurface3d 是纯虚接口，不能直接实例化");

// PS-20 Value 与 Normal 的返回类型固定，保证派生类签名一致
TEST(PlaneSurfaceTypes, InterfaceSignaturesAreStable)
{
    PlaneFixture f;

    // decltype 校验：返回类型为值类型，不是引用，也不是指针
    static_assert(std::is_same<decltype(f.plane.Value(0.0, 0.0)), BpxPoint3d>::value,
                  "Value 应返回 BpxPoint3d 值");
    static_assert(std::is_same<decltype(f.plane.Normal(0.0, 0.0)), BpxVector3d>::value,
                  "Normal 应返回 BpxVector3d 值");

    // Clone 的返回类型不随具体类变化，多态替换不需要改调用方
    static_assert(std::is_same<decltype(f.plane.Clone()),
                               BpxHandle<BpxSurface3d>>::value,
                  "Clone 应返回 unique_ptr<BpxSurface3d>");
}
