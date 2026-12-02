/**
 * @file    test_BpxIntersectPatch.cpp
 * @brief   P3 显式域 API 用例（PF）
 * @ingroup Tests
 *
 * @details
 *   显式域的意义只有两条，测试也只盯这两条：
 *   1. 窗口内的结果必须留下（不能因为名义域窄而漏解）；
 *   2. 窗口外的结果必须去掉（端点要落在窗口边界上，不是悬在面外）。
 *   具体点坐标只做「落在两面/在窗口内」复核，不钉数值。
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
#include "BpxFFIntersectAlgo.h"
#include "BpxHandle.h"
#include "BpxIntersectSupportAlgo.h"
#include "BpxLFIntersectAlgo.h"
#include "BpxLine3d.h"
#include "BpxMath.h"
#include "BpxPlaneSurface.h"
#include "BpxSphereSurface.h"

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>

namespace
{
constexpr double kPi = 3.141592653589793238462643383279502884;

/// 由曲面 + 显式窗口直接组一个补片
BpxSurfacePatch MakePatch(const BpxHandle<BpxSurface3d>& surface,
                          double uMin, double uMax,
                          double vMin, double vMax)
{
    BpxSurfacePatch patch = BpxIntersectSupportAlgo::PatchFromDomain(surface);
    patch.UMin = uMin;
    patch.UMax = uMax;
    patch.VMin = vMin;
    patch.VMax = vMax;
    return patch;
}
}  // namespace

TEST(IntersectPatch, PF01PatchContainsHandlesPeriod)
{
    BpxHandle<BpxSurface3d> cylinder = BpxMakeHandle<BpxCylinderSurface>(
        BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(0.0, 0.0, 1.0), 2.0);

    const BpxSurfacePatch patch = MakePatch(cylinder, 0.0, 2.0 * kPi, 0.0, 10.0);

    ASSERT_TRUE(patch.Valid());
    EXPECT_TRUE(BpxIntersectSupportAlgo::PatchContains(patch, 1.0, 5.0));
    EXPECT_TRUE(BpxIntersectSupportAlgo::PatchContains(patch, 2.0 * kPi, 5.0));
    EXPECT_TRUE(BpxIntersectSupportAlgo::PatchContains(patch, -0.1, 5.0));  // 平移到 2π-0.1
    EXPECT_FALSE(BpxIntersectSupportAlgo::PatchContains(patch, 1.0, 11.0));
    EXPECT_FALSE(BpxIntersectSupportAlgo::PatchContains(patch, 1.0, -1.0));
}

TEST(IntersectPatch, PF02InvalidPatchIsUnsupported)
{
    const BpxFFIntersectResult ff =
        BpxFFIntersectAlgo::Intersect(BpxSurfacePatch{}, BpxSurfacePatch{});
    EXPECT_EQ(ff.Status, BpxIntersectStatus::Unsupported);

    const BpxLine3d line(BpxPoint3d(-10.0, 0.0, 0.0),
                         BpxVector3d(1.0, 0.0, 0.0));
    const BpxLFIntersectResult lf =
        BpxLFIntersectAlgo::Intersect(line, BpxSurfacePatch{});
    EXPECT_EQ(lf.Status, BpxIntersectStatus::Unsupported);
}

TEST(IntersectPatch, PF03FFPatchClipsCircleToHalfPlane)
{
    BpxHandle<BpxSurface3d> sphere =
        BpxMakeHandle<BpxSphereSurface>(BpxPoint3d(0.0, 0.0, 0.0), 5.0);

    // z = 0 的平面：u 沿 x，v 沿 y；窗口只留 x ∈ [-5, 0]
    BpxHandle<BpxSurface3d> plane = BpxMakeHandle<BpxPlaneSurface>(
        BpxPoint3d(-5.0, -5.0, 0.0), BpxVector3d(1.0, 0.0, 0.0),
        BpxVector3d(0.0, 1.0, 0.0));

    const BpxSurfacePatch sphereDomain =
        MakePatch(sphere, 0.0, 2.0 * kPi, 0.0, kPi);
    const BpxSurfacePatch halfPlane =
        MakePatch(plane, 0.0, 5.0, 0.0, 10.0);  // u∈[0,5] → x∈[-5,0]

    BpxFFIntersectOptions options;
    options.SeedSamplesPerDirection = 16;

    const BpxFFIntersectResult result =
        BpxFFIntersectAlgo::Intersect(sphereDomain, halfPlane,
                                      BpxDefaultTolerance(), options);

    EXPECT_EQ(result.Status, BpxIntersectStatus::Ok);
    ASSERT_FALSE(result.Curves.empty());

    for (const BpxIntersectPolyline& curve : result.Curves)
    {
        for (const BpxPoint3d& point : curve.Points)
            EXPECT_LE(point.X(), 1e-3);

        // 裁剪后的端点应在窗口边界 x = 0 附近
        EXPECT_NEAR(curve.Points.front().X(), 0.0, 1e-2);
        EXPECT_NEAR(curve.Points.back().X(), 0.0, 1e-2);
    }
}

TEST(IntersectPatch, PF04LFPatchRestoresUnboundedVForCylinder)
{
    BpxHandle<BpxSurface3d> cylinder = BpxMakeHandle<BpxCylinderSurface>(
        BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(0.0, 0.0, 1.0), 2.0);

    // z = 20 处横穿柱面：名义域 v∈[0,1] 根本够不到
    const BpxLine3d line(BpxPoint3d(-10.0, 0.0, 20.0),
                         BpxVector3d(1.0, 0.0, 0.0));

    const BpxSurfacePatch tallPatch =
        MakePatch(cylinder, 0.0, 2.0 * kPi, 0.0, 40.0);
    const BpxSurfacePatch shortPatch =
        MakePatch(cylinder, 0.0, 2.0 * kPi, 0.0, 10.0);

    const BpxLFIntersectResult within =
        BpxLFIntersectAlgo::Intersect(line, tallPatch);
    ASSERT_EQ(within.Status, BpxIntersectStatus::Ok);
    ASSERT_EQ(within.Hits.size(), 2u);

    for (const BpxLFIntersectHit& hit : within.Hits)
        EXPECT_NEAR(hit.Point.Z(), 20.0, 1e-6);

    const BpxLFIntersectResult outside =
        BpxLFIntersectAlgo::Intersect(line, shortPatch);
    EXPECT_EQ(outside.Status, BpxIntersectStatus::NoIntersection);
    EXPECT_TRUE(outside.Hits.empty());
}
