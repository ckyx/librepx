/**
 * @file  test_BpxPoint3d.cpp
 * @brief BpxPoint3d 单元测试（用例编号 P3-xx，与 Tests/README.md 用例矩阵对应）
 *
 * 覆盖目标：构造与存取、值语义、欧氏距离的数学性质、极端量级与 IEEE-754 传播。
 * 说明：Distance2 命名沿用历史，语义是**欧氏距离**，断言按距离语义编写。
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
#include <limits>
#include <vector>

namespace
{
// 几何量容差：mm 制下 1e-12 足以覆盖 double 舍入误差
constexpr double kTol = 1e-12;
}  // namespace

// --------------------------------------------------------------- 构造与访问器
// P3-01 构造后各分量原样保存
TEST(Point3dConstruction, StoresCoordinates)
{
    BpxPoint3d p(1.5, -2.25, 3.75);

    EXPECT_DOUBLE_EQ(p.X(), 1.5);
    EXPECT_DOUBLE_EQ(p.Y(), -2.25);
    EXPECT_DOUBLE_EQ(p.Z(), 3.75);
}

// P3-02 原点与负零：不做符号特殊处理，也不产生 -0.0 残留
TEST(Point3dConstruction, AcceptsZeroAndNegativeZero)
{
    BpxPoint3d origin(0.0, 0.0, 0.0);
    BpxPoint3d negativeZero(-0.0, -0.0, -0.0);

    EXPECT_DOUBLE_EQ(origin.X(), 0.0);
    EXPECT_DOUBLE_EQ(origin.Y(), 0.0);
    EXPECT_DOUBLE_EQ(origin.Z(), 0.0);
    EXPECT_DOUBLE_EQ(negativeZero.Distance2(origin), 0.0);
}

// P3-03 负坐标（点云/坐标系反号场景）
TEST(Point3dConstruction, AcceptsNegativeCoordinates)
{
    BpxPoint3d p(-12.0, -0.5, -1024.0);

    EXPECT_DOUBLE_EQ(p.X(), -12.0);
    EXPECT_DOUBLE_EQ(p.Y(), -0.5);
    EXPECT_DOUBLE_EQ(p.Z(), -1024.0);
}

// P3-04 极端量级：大坐标不截断、小坐标不下溢
TEST(Point3dConstruction, AcceptsLargeAndSmallMagnitudes)
{
    BpxPoint3d large(1e150, -1e150, 1e150);
    BpxPoint3d small(1e-150, -1e-150, 1e-150);

    EXPECT_DOUBLE_EQ(large.X(), 1e150);
    EXPECT_DOUBLE_EQ(small.Z(), 1e-150);
    EXPECT_DOUBLE_EQ(small.Y(), -1e-150);
}

// P3-05 值语义：拷贝构造/赋值后互不影响
TEST(Point3dSemantics, CopyIsIndependent)
{
    BpxPoint3d source(2.0, 4.0, 6.0);
    BpxPoint3d copy(source);

    EXPECT_DOUBLE_EQ(copy.X(), source.X());
    EXPECT_DOUBLE_EQ(copy.Z(), source.Z());

    copy = BpxPoint3d(7.0, 8.0, 9.0);
    EXPECT_DOUBLE_EQ(source.X(), 2.0);
    EXPECT_DOUBLE_EQ(copy.X(), 7.0);
}

// P3-06 const 对象可读：访问器必须为 const
TEST(Point3dSemantics, ConstObjectIsReadable)
{
    const BpxPoint3d p(3.0, 4.0, 12.0);

    EXPECT_DOUBLE_EQ(p.X(), 3.0);
    EXPECT_NEAR(p.Distance2(BpxPoint3d(0.0, 0.0, 0.0)), 13.0, kTol);
}

// ------------------------------------------------------------------ 距离计算
// P3-07 自距离为 0
TEST(Point3dDistance, ZeroForIdenticalPoints)
{
    BpxPoint3d p(-3.5, 7.25, 0.125);

    EXPECT_DOUBLE_EQ(p.Distance2(p), 0.0);
}

// P3-08 单轴平移：距离等于该轴位移绝对值（三个轴分别验证）
TEST(Point3dDistance, AlongEachAxis)
{
    BpxPoint3d origin(0.0, 0.0, 0.0);

    EXPECT_NEAR(origin.Distance2(BpxPoint3d(5.0, 0.0, 0.0)), 5.0, kTol);
    EXPECT_NEAR(origin.Distance2(BpxPoint3d(0.0, 5.0, 0.0)), 5.0, kTol);
    EXPECT_NEAR(origin.Distance2(BpxPoint3d(0.0, 0.0, 5.0)), 5.0, kTol);
}

// P3-09 3-4-5 勾股（平面内），且对称
TEST(Point3dDistance, ThreeFourFiveTriangle)
{
    BpxPoint3d a(0.0, 0.0, 0.0);
    BpxPoint3d b(3.0, 4.0, 0.0);

    EXPECT_NEAR(a.Distance2(b), 5.0, kTol);
    EXPECT_NEAR(b.Distance2(a), 5.0, kTol);
}

// P3-10 单位立方体空间对角线 √3
TEST(Point3dDistance, UnitCubeDiagonal)
{
    EXPECT_NEAR(BpxPoint3d(0.0, 0.0, 0.0).Distance2(BpxPoint3d(1.0, 1.0, 1.0)),
                std::sqrt(3.0), kTol);
}

// P3-11 对称性 + 坐标整体取反不变
TEST(Point3dDistance, SymmetricAndSignInvariant)
{
    BpxPoint3d a(1.0, -2.0, 3.0);
    BpxPoint3d b(-4.0, 5.0, -6.0);

    const double ab = a.Distance2(b);
    const double ba = b.Distance2(a);

    EXPECT_DOUBLE_EQ(ab, ba);
    // 差值向量为 (5, -7, 9)
    EXPECT_NEAR(ab, std::sqrt(155.0), kTol);

    EXPECT_DOUBLE_EQ(BpxPoint3d(-1.0, 2.0, -3.0).Distance2(BpxPoint3d(4.0, -5.0, 6.0)), ab);
}

// P3-12 亚微米级位移精度（激光冲击成形的位移量级）
TEST(Point3dDistance, SubMicronPrecision)
{
    BpxPoint3d origin(0.0, 0.0, 0.0);
    BpxPoint3d shifted(1e-9, 2e-9, 0.0);

    EXPECT_NEAR(origin.Distance2(shifted), std::sqrt(5.0) * 1e-9, 1e-18);
}

// P3-13 大坐标：先差值再平方，1e100 量级不中途溢出
TEST(Point3dDistance, LargeCoordinatesNoOverflow)
{
    BpxPoint3d a(0.0, 0.0, 0.0);
    BpxPoint3d b(3e100, 4e100, 0.0);

    EXPECT_NEAR(a.Distance2(b) / 5e100, 1.0, 1e-12);
}

// P3-14 NaN 按 IEEE-754 传播（行为记录，避免上层误以为会抛异常）
TEST(Point3dDistance, PropagatesNaN)
{
    const double nan = std::numeric_limits<double>::quiet_NaN();
    BpxPoint3d a(nan, 0.0, 0.0);
    BpxPoint3d b(0.0, 0.0, 0.0);

    EXPECT_TRUE(std::isnan(a.Distance2(b)));
}

// P3-15 点集上的距离矩阵性质：非负、自反、对称
TEST(Point3dDistance, DistanceMatrixProperties)
{
    const std::vector<BpxPoint3d> points = {
        BpxPoint3d(0.0, 0.0, 0.0),
        BpxPoint3d(1.0, 0.0, 0.0),
        BpxPoint3d(0.0, 2.0, 0.0),
        BpxPoint3d(0.0, 0.0, 3.0),
        BpxPoint3d(-1.0, -2.0, -3.0),
    };

    for (const BpxPoint3d& a : points)
    {
        EXPECT_DOUBLE_EQ(a.Distance2(a), 0.0);
        for (const BpxPoint3d& b : points)
        {
            const double d = a.Distance2(b);
            EXPECT_GE(d, 0.0);
            EXPECT_DOUBLE_EQ(d, b.Distance2(a));
        }
    }
}

// --------------------------------------------------------------- 点 + 向量
// P3-16 平移语义：点沿向量移动，位移后距离等于向量模长；零向量不移动
TEST(Point3dTranslation, PlusVectorTranslatesByVectorLength)
{
    const BpxPoint3d origin(1.0, 2.0, 3.0);
    const BpxVector3d offset(10.0, 0.0, 0.0);

    const BpxPoint3d moved = origin + offset;
    EXPECT_DOUBLE_EQ(moved.X(), 11.0);
    EXPECT_DOUBLE_EQ(moved.Y(), 2.0);
    EXPECT_DOUBLE_EQ(moved.Z(), 3.0);

    EXPECT_NEAR(origin.Distance2(moved), offset.Length(), kTol);

    // 零向量平移是恒等运算
    const BpxVector3d none(0.0, 0.0, 0.0);
    const BpxPoint3d same = origin + none;
    EXPECT_DOUBLE_EQ(same.X(), origin.X());
    EXPECT_DOUBLE_EQ(same.Y(), origin.Y());
    EXPECT_DOUBLE_EQ(same.Z(), origin.Z());

    // 源对象不被修改：点仍是值类型
    EXPECT_DOUBLE_EQ(origin.X(), 1.0);
}

// P3-17 参数平面的取点形态：O + u·U + v·V 按左结合逐次平移
TEST(Point3dTranslation, ChainedTranslationMatchesParametricForm)
{
    const BpxPoint3d origin(0.0, 0.0, 5.0);
    const BpxVector3d u(2.0, 0.0, 0.0);
    const BpxVector3d v(0.0, 3.0, 0.0);

    const BpxPoint3d atU1V2 = origin + u * 1.0 + v * 2.0;

    EXPECT_DOUBLE_EQ(atU1V2.X(), 2.0);
    EXPECT_DOUBLE_EQ(atU1V2.Y(), 6.0);
    EXPECT_DOUBLE_EQ(atU1V2.Z(), 5.0);
}
