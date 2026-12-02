/**
 * @file  test_BpxVector3d.cpp
 * @brief BpxVector3d 单元测试（用例编号 VC-xx）
 *
 * 覆盖目标：分量存取、模长计算的完整性（三轴各测一遍）、符号不变性、
 * 极端量级与亚微米精度、值语义。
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

#include "BpxPoint3d.h"
#include "BpxVector3d.h"

#include <cmath>

namespace
{
constexpr double kTol = 1e-12;
}  // namespace

// --------------------------------------------------------------- 构造与访问器
// VC-01 分量保存
TEST(Vector3dConstruction, StoresComponents)
{
    BpxVector3d v(1.5, -2.25, 3.75);

    EXPECT_DOUBLE_EQ(v.X(), 1.5);
    EXPECT_DOUBLE_EQ(v.Y(), -2.25);
    EXPECT_DOUBLE_EQ(v.Z(), 3.75);
}

// VC-02 零向量：模长为 0（拓扑层据此拒绝零方向直线）
TEST(Vector3dConstruction, AcceptsZeroVector)
{
    BpxVector3d zero(0.0, 0.0, 0.0);

    EXPECT_DOUBLE_EQ(zero.X(), 0.0);
    EXPECT_DOUBLE_EQ(zero.Length(), 0.0);
}

// VC-03 const 向量可读
TEST(Vector3dSemantics, ConstVectorIsReadable)
{
    const BpxVector3d v(3.0, 4.0, 0.0);

    EXPECT_DOUBLE_EQ(v.X(), 3.0);
    EXPECT_NEAR(v.Length(), 5.0, kTol);
}

// ------------------------------------------------------------------ 模长计算
// VC-04 单个分量独立贡献模长（回归「只乘 X 分量」的历史缺陷）
TEST(Vector3dLength, AllComponentsContribute)
{
    EXPECT_NEAR(BpxVector3d(5.0, 0.0, 0.0).Length(), 5.0, kTol);
    EXPECT_NEAR(BpxVector3d(0.0, 5.0, 0.0).Length(), 5.0, kTol);
    EXPECT_NEAR(BpxVector3d(0.0, 0.0, 5.0).Length(), 5.0, kTol);
}

// VC-05 已知值：3-4-5、√3、(2,-3,6)→7
TEST(Vector3dLength, KnownValues)
{
    EXPECT_NEAR(BpxVector3d(3.0, 4.0, 0.0).Length(), 5.0, kTol);
    EXPECT_NEAR(BpxVector3d(1.0, 1.0, 1.0).Length(), std::sqrt(3.0), kTol);
    EXPECT_NEAR(BpxVector3d(2.0, -3.0, 6.0).Length(), 7.0, kTol);
}

// VC-06 方向取反不影响模长
TEST(Vector3dLength, SignInvariant)
{
    BpxVector3d v(1.0, -2.0, 2.0);
    BpxVector3d mirrored(-1.0, 2.0, -2.0);

    EXPECT_NEAR(v.Length(), 3.0, kTol);
    EXPECT_DOUBLE_EQ(v.Length(), mirrored.Length());
}

// VC-07 大分量不中途溢出（1e150 的平方=1e300 < DBL_MAX）
TEST(Vector3dLength, LargeMagnitudeNoOverflow)
{
    BpxVector3d v(3e150, 4e150, 0.0);

    EXPECT_NEAR(v.Length() / 5e150, 1.0, 1e-12);
}

// VC-08 亚微米量级的模长精度
TEST(Vector3dLength, SubMicronPrecision)
{
    BpxVector3d v(1e-9, 2e-9, 0.0);

    EXPECT_NEAR(v.Length(), std::sqrt(5.0) * 1e-9, 1e-18);
}

// --------------------------------------------------------------- 值语义
// VC-09 拷贝后独立
TEST(Vector3dSemantics, CopyIsIndependent)
{
    BpxVector3d v(1.0, 2.0, 3.0);
    BpxVector3d copy(v);

    EXPECT_DOUBLE_EQ(copy.Z(), 3.0);

    copy = BpxVector3d(7.0, 8.0, 9.0);
    EXPECT_DOUBLE_EQ(v.X(), 1.0);
    EXPECT_DOUBLE_EQ(copy.X(), 7.0);
}

// --------------------------------------------------------------- 默认构造
// VC-10 默认构造得零向量：供成员对象先占位、构造期再赋值（如 BpxPlaneSurface::m_Normal）
TEST(Vector3dConstruction, DefaultConstructsZeroVector)
{
    BpxVector3d v;

    EXPECT_DOUBLE_EQ(v.X(), 0.0);
    EXPECT_DOUBLE_EQ(v.Y(), 0.0);
    EXPECT_DOUBLE_EQ(v.Z(), 0.0);
    EXPECT_DOUBLE_EQ(v.Length(), 0.0);
}

// ------------------------------------------------------------------ 数乘
// VC-11 数乘逐分量缩放，负数反向，零缩放得零向量
TEST(Vector3dScale, MultipliesEveryComponent)
{
    const BpxVector3d v(1.0, -2.0, 3.0);

    const BpxVector3d doubled = v * 2.0;
    EXPECT_DOUBLE_EQ(doubled.X(), 2.0);
    EXPECT_DOUBLE_EQ(doubled.Y(), -4.0);
    EXPECT_DOUBLE_EQ(doubled.Z(), 6.0);

    const BpxVector3d flipped = v * -1.0;
    EXPECT_DOUBLE_EQ(flipped.X(), -1.0);
    EXPECT_DOUBLE_EQ(flipped.Z(), -3.0);

    const BpxVector3d zeroed = v * 0.0;
    EXPECT_DOUBLE_EQ(zeroed.Length(), 0.0);

    // 模长按 |scalar| 线性缩放
    EXPECT_NEAR(v.Length(), std::sqrt(14.0), kTol);
    EXPECT_NEAR(doubled.Length() / v.Length(), 2.0, kTol);
}

// ------------------------------------------------------------------ 叉积
// VC-12 右手系基底：x̂ × ŷ = ẑ，ŷ × ẑ = x̂，ẑ × x̂ = ŷ
TEST(Vector3dCross, BasisFollowsRightHandRule)
{
    const BpxVector3d x(1.0, 0.0, 0.0);
    const BpxVector3d y(0.0, 1.0, 0.0);
    const BpxVector3d z(0.0, 0.0, 1.0);

    const BpxVector3d xy = x.Cross(y);
    EXPECT_NEAR(xy.X(), 0.0, kTol);
    EXPECT_NEAR(xy.Y(), 0.0, kTol);
    EXPECT_NEAR(xy.Z(), 1.0, kTol);

    const BpxVector3d yz = y.Cross(z);
    EXPECT_NEAR(yz.X(), 1.0, kTol);
    EXPECT_NEAR(yz.Z(), 0.0, kTol);

    const BpxVector3d zx = z.Cross(x);
    EXPECT_NEAR(zx.X(), 0.0, kTol);
    EXPECT_NEAR(zx.Y(), 1.0, kTol);
}

// VC-13 反交换律：a × b = -(b × a)；自叉积与平行向量叉积均为零向量
TEST(Vector3dCross, IsAntisymmetricAndVanishesWhenParallel)
{
    const BpxVector3d a(1.0, 2.0, 3.0);
    const BpxVector3d b(4.0, 5.0, 6.0);

    const BpxVector3d ab = a.Cross(b);
    const BpxVector3d ba = b.Cross(a);

    EXPECT_DOUBLE_EQ(ab.X(), -ba.X());
    EXPECT_DOUBLE_EQ(ab.Y(), -ba.Y());
    EXPECT_DOUBLE_EQ(ab.Z(), -ba.Z());

    EXPECT_DOUBLE_EQ(a.Cross(a).Length(), 0.0);
    EXPECT_DOUBLE_EQ(a.Cross(a * 3.0).Length(), 0.0);
}

// VC-14 垂直向量叉积的模长等于两者模长之积：|a × b| = |a||b| sinθ
TEST(Vector3dCross, PerpendicularMagnitudeIsProductOfLengths)
{
    const BpxVector3d a(3.0, 0.0, 0.0);
    const BpxVector3d b(0.0, 4.0, 0.0);

    EXPECT_NEAR(a.Cross(b).Length(), 12.0, kTol);

    // 非垂直时按 sinθ 缩放：(1,1,0) 与 (1,0,0)，θ = 45°
    // |c| = √2、|d| = 1、sin45° = √2/2，因此 |c × d| = 1
    const BpxVector3d c(1.0, 1.0, 0.0);
    const BpxVector3d d(1.0, 0.0, 0.0);
    EXPECT_NEAR(c.Cross(d).Length(), 1.0, kTol);
}

// --------------------------------------------------------------- 单位化
// VC-15 单位化保持方向、模长归 1；3-4-5 与任意方向都成立
TEST(Vector3dNormalized, ProducesUnitLengthSameDirection)
{
    const BpxVector3d v(3.0, 4.0, 0.0);
    const BpxVector3d unit = v.Normalized();

    EXPECT_NEAR(unit.Length(), 1.0, kTol);
    EXPECT_NEAR(unit.X(), 0.6, kTol);
    EXPECT_NEAR(unit.Y(), 0.8, kTol);
    EXPECT_NEAR(unit.Z(), 0.0, kTol);

    // 与原向量同向：夹角余弦为 1
    const BpxVector3d w(1.0, -2.0, 2.0);
    const BpxVector3d wUnit = w.Normalized();
    const double cosine = wUnit.X() * w.X() + wUnit.Y() * w.Y() + wUnit.Z() * w.Z();
    EXPECT_NEAR(cosine / w.Length(), 1.0, kTol);
}

// VC-16 零向量单位化返回零向量，不产生 NaN/Inf
TEST(Vector3dNormalized, ZeroVectorReturnsZeroInsteadOfNaN)
{
    const BpxVector3d zero(0.0, 0.0, 0.0);
    const BpxVector3d unit = zero.Normalized();

    EXPECT_DOUBLE_EQ(unit.X(), 0.0);
    EXPECT_DOUBLE_EQ(unit.Y(), 0.0);
    EXPECT_DOUBLE_EQ(unit.Z(), 0.0);
    EXPECT_DOUBLE_EQ(unit.Length(), 0.0);

    EXPECT_TRUE(std::isfinite(unit.X()));
    EXPECT_TRUE(std::isfinite(unit.Y()));
    EXPECT_TRUE(std::isfinite(unit.Z()));
}

// ------------------------------------------------------------------ 减法
// VC-17 逐分量相减；自身相减得零向量；a - b 与 b - a 等长反向
TEST(Vector3dSubtract, SubtractsComponentwise)
{
    const BpxVector3d a(10.0, 20.0, 30.0);
    const BpxVector3d b(1.0, 2.0, 4.0);

    const BpxVector3d d = a - b;
    EXPECT_DOUBLE_EQ(d.X(), 9.0);
    EXPECT_DOUBLE_EQ(d.Y(), 18.0);
    EXPECT_DOUBLE_EQ(d.Z(), 26.0);

    EXPECT_DOUBLE_EQ((a - a).Length(), 0.0);

    const BpxVector3d reverse = b - a;
    EXPECT_DOUBLE_EQ(reverse.X(), -d.X());
    EXPECT_DOUBLE_EQ(reverse.Y(), -d.Y());
    EXPECT_DOUBLE_EQ(reverse.Z(), -d.Z());
    EXPECT_DOUBLE_EQ(d.Length(), reverse.Length());
}

// VC-18 减法的几何含义：|a - b| 等于两个位移末端之间的距离
TEST(Vector3dSubtract, LengthEqualsDistanceBetweenEndpoints)
{
    const BpxPoint3d origin(0.0, 0.0, 0.0);

    const BpxVector3d a(3.0, 0.0, 0.0);
    const BpxVector3d b(0.0, 4.0, 0.0);

    const BpxPoint3d endA = origin + a;
    const BpxPoint3d endB = origin + b;

    EXPECT_NEAR((a - b).Length(), endA.Distance2(endB), kTol);
    EXPECT_NEAR((a - b).Length(), 5.0, kTol);
}

// ------------------------------------------------------------------ 取反
// VC-19 一元负号：分量取负、模长不变、两次取反回到原值
TEST(Vector3dNegate, FlipsDirectionKeepsLength)
{
    const BpxVector3d v(1.0, -2.0, 3.0);

    const BpxVector3d negated = -v;
    EXPECT_DOUBLE_EQ(negated.X(), -1.0);
    EXPECT_DOUBLE_EQ(negated.Y(), 2.0);
    EXPECT_DOUBLE_EQ(negated.Z(), -3.0);

    EXPECT_DOUBLE_EQ(negated.Length(), v.Length());

    const BpxVector3d back = -negated;
    EXPECT_DOUBLE_EQ(back.X(), v.X());
    EXPECT_DOUBLE_EQ(back.Y(), v.Y());
    EXPECT_DOUBLE_EQ(back.Z(), v.Z());

    // 零向量取反仍是零向量，不产生 -0.0 之外的可观测差异
    const BpxVector3d zero;
    EXPECT_DOUBLE_EQ((-zero).Length(), 0.0);
}
