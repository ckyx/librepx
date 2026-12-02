/**
 * @file    test_BpxIntersectSupportAlgo.cpp
 * @brief   P0 基础件用例：曲面偏导（SD）、有界补片（SP）、残差校验（RS）
 * @ingroup Tests
 *
 * @details
 *   偏导用例把解析分支同时和「闭式结构性质」与「中心差分」对拍：结构性质
 *   （|Du| 等于局部尺度、Du⊥法向）保证公式不是抄错符号，差分对拍保证它没
 *   写反方向。差分本身的舍入误差约 eps·|P|/h ≈ 3e-8，所以对拍容差取 1e-6，
 *   比它再紧没有意义。
 *
 *   补片用例只验证「参数域真的被用上了」与周期标记的传递，不去钉具体盒值。
 *   残差用例用两张互相垂直的平面做基准（真值可算），再加一个柱面-平面的
 *   切触点，验证 `Tangential` 判据。
 */
#include "BpxCylinderSurface.h"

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
#include "BpxHandle.h"
#include "BpxMath.h"
#include "BpxIntersectResidualAlgo.h"
#include "BpxIntersectSupportAlgo.h"
#include "BpxPlaneSurface.h"
#include "BpxSphereSurface.h"
#include "BpxSurfaceDerivativeAlgo.h"
#include "BpxTorusSurface.h"

#include <gtest/gtest.h>

#include <cmath>

namespace
{
constexpr double kPi = 3.141592653589793238462643383279502884;

/// 中心差分参考值（与实现里的步长无关，用于对拍解析分支）
BpxVector3d CentralDifference(const BpxSurface3d& surface,
                              double u,
                              double v,
                              bool alongU,
                              double step)
{
    const BpxPoint3d plus = alongU ? surface.Value(u + step, v)
                                   : surface.Value(u, v + step);
    const BpxPoint3d minus = alongU ? surface.Value(u - step, v)
                                    : surface.Value(u, v - step);
    return BpxNsMath::VectorBetween(minus, plus) * (1.0 / (2.0 * step));
}

double Length(const BpxVector3d& vector) { return vector.Length(); }
}  // namespace

// ---------------------------------------------------------------------------
// SD：曲面一阶偏导
// ---------------------------------------------------------------------------

TEST(SurfaceDerivativeAlgo, SD01PlaneIsExact)
{
    const BpxVector3d uDir(1.0, 0.0, 0.0);
    const BpxVector3d vDir(0.0, 1.0, 0.0);
    const BpxPlaneSurface plane(BpxPoint3d(0.0, 0.0, 0.0), uDir, vDir);

    const BpxSurfaceDerivative derivative =
        BpxSurfaceDerivativeAlgo::Evaluate(plane, 3.5, -2.0);

    ASSERT_TRUE(derivative.Valid);
    EXPECT_TRUE(derivative.Analytic);
    EXPECT_DOUBLE_EQ(derivative.Du.X(), 1.0);
    EXPECT_DOUBLE_EQ(derivative.Du.Y(), 0.0);
    EXPECT_DOUBLE_EQ(derivative.Dv.Y(), 1.0);
    EXPECT_NEAR(derivative.Point.Z(), 0.0, 1e-15);
}

TEST(SurfaceDerivativeAlgo, SD02CylinderMatchesGeometry)
{
    const BpxCylinderSurface cylinder(BpxPoint3d(0.0, 0.0, 0.0),
                                      BpxVector3d(0.0, 0.0, 1.0),
                                      2.0);

    const double u = 0.7;
    const double v = 12.0;
    const BpxSurfaceDerivative derivative =
        BpxSurfaceDerivativeAlgo::Evaluate(cylinder, u, v);

    ASSERT_TRUE(derivative.Valid);
    EXPECT_TRUE(derivative.Analytic);

    // 结构性质：|Du| = r，Du ⊥ 轴向，Dv = 轴向
    EXPECT_NEAR(Length(derivative.Du), 2.0, 1e-12);
    EXPECT_NEAR(BpxNsMath::Dot(derivative.Du, cylinder.AxisDirection()), 0.0, 1e-12);
    EXPECT_NEAR(BpxNsMath::Dot(derivative.Dv, cylinder.AxisDirection()), 1.0, 1e-12);

    // 与中心差分对拍
    const BpxVector3d referenceU =
        CentralDifference(cylinder, u, v, true, 1e-6);
    const BpxVector3d referenceV =
        CentralDifference(cylinder, u, v, false, 1e-6);

    EXPECT_NEAR(Length(BpxNsMath::Add(derivative.Du, referenceU * -1.0)), 0.0, 1e-6);
    EXPECT_NEAR(Length(BpxNsMath::Add(derivative.Dv, referenceV * -1.0)), 0.0, 1e-6);
}

TEST(SurfaceDerivativeAlgo, SD03SphereIsOrthogonalToNormal)
{
    const BpxSphereSurface sphere(BpxPoint3d(1.0, -2.0, 3.0), 5.0);

    const double u = 2.1;
    const double v = 1.2;
    const BpxSurfaceDerivative derivative =
        BpxSurfaceDerivativeAlgo::Evaluate(sphere, u, v);

    ASSERT_TRUE(derivative.Valid);
    EXPECT_TRUE(derivative.Analytic);

    const BpxVector3d normal =
        sphere.Normal(u, v).Normalized();

    EXPECT_NEAR(BpxNsMath::Dot(derivative.Du.Normalized(), normal), 0.0, 1e-12);
    EXPECT_NEAR(BpxNsMath::Dot(derivative.Dv.Normalized(), normal), 0.0, 1e-12);

    const BpxVector3d referenceU =
        CentralDifference(sphere, u, v, true, 1e-6);
    EXPECT_NEAR(Length(BpxNsMath::Add(derivative.Du, referenceU * -1.0)), 0.0, 1e-6);
}

TEST(SurfaceDerivativeAlgo, SD04TorusRadialScale)
{
    const BpxTorusSurface torus(BpxPoint3d(0.0, 0.0, 0.0),
                                BpxVector3d(0.0, 0.0, 1.0),
                                5.0,
                                1.0);

    // v = 0 处 ρ = R + r = 6，|Du| 应正好是 6
    const double u = 0.3;
    const BpxSurfaceDerivative derivative =
        BpxSurfaceDerivativeAlgo::Evaluate(torus, u, 0.0);

    ASSERT_TRUE(derivative.Valid);
    EXPECT_TRUE(derivative.Analytic);
    EXPECT_NEAR(Length(derivative.Du), 6.0, 1e-12);

    // v = π/2 处 ρ = R = 5，Dv 应正好是 r = 1
    const BpxSurfaceDerivative meridian =
        BpxSurfaceDerivativeAlgo::Evaluate(torus, u, 0.5 * kPi);
    ASSERT_TRUE(meridian.Valid);
    EXPECT_NEAR(Length(meridian.Dv), 1.0, 1e-12);

    // 两个方向都垂直于法向
    const BpxVector3d normal =
        torus.Normal(u, 0.4).Normalized();
    const BpxSurfaceDerivative check =
        BpxSurfaceDerivativeAlgo::Evaluate(torus, u, 0.4);
    EXPECT_NEAR(BpxNsMath::Dot(check.Du.Normalized(), normal), 0.0, 1e-12);
    EXPECT_NEAR(BpxNsMath::Dot(check.Dv.Normalized(), normal), 0.0, 1e-12);
}

// ---------------------------------------------------------------------------
// SP：有界补片
// ---------------------------------------------------------------------------

TEST(SurfacePatchBoxAlgo, SP01PatchFromDomainCarriesFlags)
{
    BpxHandle<BpxSurface3d> cylinder = BpxMakeHandle<BpxCylinderSurface>(
        BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(0.0, 0.0, 1.0), 3.0);

    const BpxSurfacePatch patch = BpxIntersectSupportAlgo::PatchFromDomain(cylinder);

    ASSERT_TRUE(patch.Valid());
    EXPECT_TRUE(patch.PeriodicU);
    EXPECT_FALSE(patch.PeriodicV);
    EXPECT_NEAR(patch.UMin, 0.0, 1e-12);
    EXPECT_NEAR(patch.UMax, 2.0 * kPi, 1e-12);
}

TEST(SurfacePatchBoxAlgo, SP02NullAndDegeneratePatchesAreInvalid)
{
    const BpxSurfacePatch empty;
    EXPECT_FALSE(empty.Valid());
    EXPECT_FALSE(BpxIntersectSupportAlgo::PatchBox(empty).Valid);

    BpxHandle<BpxSurface3d> plane = BpxMakeHandle<BpxPlaneSurface>(
        BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(1.0, 0.0, 0.0),
        BpxVector3d(0.0, 1.0, 0.0));

    BpxSurfacePatch collapsed = BpxIntersectSupportAlgo::PatchFromDomain(plane);
    collapsed.VMax = collapsed.VMin;
    EXPECT_FALSE(collapsed.Valid());
}

TEST(SurfacePatchBoxAlgo, SP03PatchBoxUsesExplicitVRange)
{
    BpxHandle<BpxSurface3d> cylinder = BpxMakeHandle<BpxCylinderSurface>(
        BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(0.0, 0.0, 1.0), 3.0);

    BpxSurfacePatch patch = BpxIntersectSupportAlgo::PatchFromDomain(cylinder);
    // 圆柱的 v 名义域是占位的 [0,1]，显式改成 -30..30 才能覆盖真实高度
    patch.VMin = -30.0;
    patch.VMax = 30.0;

    const BpxSurfacePatchBox box = BpxIntersectSupportAlgo::PatchBox(patch, 9);

    ASSERT_TRUE(box.Valid);
    EXPECT_LE(box.Min.Z(), -30.0);
    EXPECT_GE(box.Max.Z(), 30.0);
    EXPECT_GE(box.Max.X(), 3.0);
    EXPECT_LE(box.Min.X(), -3.0);
}

TEST(SurfacePatchBoxAlgo, SP04TorusPatchBoxReachesOuterRadius)
{
    BpxHandle<BpxSurface3d> torus = BpxMakeHandle<BpxTorusSurface>(
        BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(0.0, 0.0, 1.0), 5.0, 1.0);

    const BpxSurfacePatch patch = BpxIntersectSupportAlgo::PatchFromDomain(torus);
    ASSERT_TRUE(patch.Valid());

    const BpxSurfacePatchBox box = BpxIntersectSupportAlgo::PatchBox(patch, 9);

    ASSERT_TRUE(box.Valid);
    // 外圈 ±(R+r) = ±6，外扩后只会更大
    EXPECT_GE(box.Max.X(), 6.0);
    EXPECT_LE(box.Min.X(), -6.0);
    EXPECT_GE(box.Max.Z(), 1.0);
    EXPECT_LE(box.Min.Z(), -1.0);
}

// ---------------------------------------------------------------------------
// RS：残差校验
// ---------------------------------------------------------------------------

TEST(IntersectResidualAlgo, RS01PerpendicularPlanesAreTransversal)
{
    const BpxPlaneSurface planeXY(BpxPoint3d(0.0, 0.0, 0.0),
                                  BpxVector3d(1.0, 0.0, 0.0),
                                  BpxVector3d(0.0, 1.0, 0.0));
    const BpxPlaneSurface planeXZ(BpxPoint3d(0.0, 0.0, 0.0),
                                  BpxVector3d(1.0, 0.0, 0.0),
                                  BpxVector3d(0.0, 0.0, 1.0));

    const BpxIntersectResidual residual =
        BpxIntersectResidualAlgo::Evaluate(planeXY, planeXZ, BpxPoint3d(0.7, 0.0, 0.0));

    ASSERT_TRUE(residual.Valid);
    EXPECT_TRUE(residual.OnBoth(BpxDefaultTolerance()));
    EXPECT_NEAR(residual.DistanceA, 0.0, 1e-9);
    EXPECT_NEAR(residual.DistanceB, 0.0, 1e-9);
    EXPECT_NEAR(residual.NormalAngle, 0.5 * kPi, 1e-9);
    EXPECT_FALSE(residual.Tangential(BpxDefaultTolerance()));
}

TEST(IntersectResidualAlgo, RS02OffSurfaceDistanceIsMeasured)
{
    const BpxPlaneSurface planeXY(BpxPoint3d(0.0, 0.0, 0.0),
                                  BpxVector3d(1.0, 0.0, 0.0),
                                  BpxVector3d(0.0, 1.0, 0.0));
    const BpxCylinderSurface cylinder(BpxPoint3d(0.0, 0.0, 0.0),
                                      BpxVector3d(0.0, 0.0, 1.0),
                                      2.0);

    const BpxIntersectResidual residual =
        BpxIntersectResidualAlgo::Evaluate(planeXY, cylinder,
                                 BpxPoint3d(1.0, 0.0, 0.5));

    ASSERT_TRUE(residual.Valid);
    // (1,0,0.5)：到 z=0 平面 0.5，到 r=2 柱面 1.0
    EXPECT_NEAR(residual.DistanceA, 0.5, 1e-9);
    EXPECT_NEAR(residual.DistanceB, 1.0, 1e-9);
    EXPECT_FALSE(residual.OnBoth(BpxDefaultTolerance()));
}

TEST(IntersectResidualAlgo, RS03CylinderPlaneTangencyIsFlagged)
{
    const BpxCylinderSurface cylinder(BpxPoint3d(0.0, 0.0, 0.0),
                                      BpxVector3d(0.0, 0.0, 1.0),
                                      2.0);
    const BpxPlaneSurface tangentPlane(BpxPoint3d(0.0, 2.0, 0.0),
                                       BpxVector3d(1.0, 0.0, 0.0),
                                       BpxVector3d(0.0, 0.0, 1.0));

    BpxTolerance tolerance;
    tolerance.linear = 1e-6;
    tolerance.angular = 1e-6;
    const BpxIntersectResidual residual =
        BpxIntersectResidualAlgo::Evaluate(cylinder, tangentPlane,
                                 BpxPoint3d(0.0, 2.0, 0.0), tolerance);

    ASSERT_TRUE(residual.Valid);
    EXPECT_TRUE(residual.OnBoth(tolerance));
    // 柱面法向 (0,1,0) 与平面法向 (0,-1,0) 反向 → 夹角 0，属切触
    EXPECT_TRUE(residual.Tangential(tolerance));
    EXPECT_NEAR(std::abs(residual.NormalCos), 1.0, 1e-9);
}
