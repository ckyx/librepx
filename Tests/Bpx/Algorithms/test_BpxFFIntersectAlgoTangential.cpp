/**
 * @file    test_BpxFFIntersectTangential.cpp
 * @brief   P1 相切/重合/分类用例（FF-T）
 * @ingroup Tests
 *
 * @details
 *   相切类用例的判据只看「有没有把能力边界内该给的答案给出来」：
 *   - 重合面必须是 `Coincident`，且不出交线；
 *   - 相切成线必须是 `Tangential`，且曲线点确实落在两张面上；
 *   - 只碰一点时必须给 `TouchPoints`，不能假报曲线；
 *   - `TransversalOnly` 必须完全不启用等值线分支（回归保护）。
 *   具体点的坐标只做「落在面上」的复核，不钉数值——等值线精度随网格变化，
 *   钉死会让调 `ContourSamplesPerDirection` 时全是误报。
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
#include "BpxIntersectSupportAlgo.h"
#include "BpxMath.h"
#include "BpxPlaneSurface.h"
#include "BpxSphereSurface.h"

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>

namespace
{
constexpr double kPi = 3.141592653589793238462643383279502884;

/// 点是否落在曲面上（垂距判据）
bool OnSurface(const BpxSurface3d& surface,
               const BpxPoint3d& point,
               const BpxTolerance& tolerance)
{
    const BpxSurfacePointProjection projection =
        BpxIntersectSupportAlgo::ProjectPoint(surface, point, tolerance);

    return projection.Valid && projection.Distance <= tolerance.linear * 10.0;
}

/// 曲线点全部落在两张面上
bool CurveOnBoth(const BpxIntersectPolyline& curve,
                 const BpxSurface3d& first,
                 const BpxSurface3d& second,
                 const BpxTolerance& tolerance)
{
    for (const BpxPoint3d& point : curve.Points)
    {
        if (!OnSurface(first, point, tolerance) ||
            !OnSurface(second, point, tolerance))
        {
            return false;
        }
    }

    return !curve.Points.empty();
}
}  // namespace

TEST(FFIntersectTangential, FT01CoincidentPlanesReportCoincident)
{
    const BpxPlaneSurface planeA(BpxPoint3d(0.0, 0.0, 0.0),
                                 BpxVector3d(1.0, 0.0, 0.0),
                                 BpxVector3d(0.0, 1.0, 0.0));
    const BpxPlaneSurface planeB(BpxPoint3d(0.5, 0.5, 0.0),
                                 BpxVector3d(1.0, 0.0, 0.0),
                                 BpxVector3d(0.0, 1.0, 0.0));

    const BpxFFIntersectResult result =
        BpxFFIntersectAlgo::Intersect(planeA, planeB);

    EXPECT_EQ(result.Status, BpxIntersectStatus::Coincident);
    EXPECT_EQ(result.Kind, BpxIntersectKind::Coincident);
    EXPECT_TRUE(result.Curves.empty());
    EXPECT_FALSE(result.UsedContour);
}

TEST(FFIntersectTangential, FT02CoincidentCylindersReportCoincident)
{
    const BpxCylinderSurface cylinderA(BpxPoint3d(0.0, 0.0, 0.0),
                                       BpxVector3d(0.0, 0.0, 1.0), 2.0);
    const BpxCylinderSurface cylinderB(BpxPoint3d(0.0, 0.0, 0.0),
                                       BpxVector3d(0.0, 0.0, 1.0), 2.0);

    const BpxFFIntersectResult result =
        BpxFFIntersectAlgo::Intersect(cylinderA, cylinderB);

    EXPECT_EQ(result.Status, BpxIntersectStatus::Coincident);
    EXPECT_EQ(result.Kind, BpxIntersectKind::Coincident);
    EXPECT_TRUE(result.Curves.empty());
}

TEST(FFIntersectTangential, FT03OffsetParallelPlanesAreNotCoincident)
{
    const BpxPlaneSurface planeA(BpxPoint3d(0.0, 0.0, 0.0),
                                 BpxVector3d(1.0, 0.0, 0.0),
                                 BpxVector3d(0.0, 1.0, 0.0));
    const BpxPlaneSurface planeB(BpxPoint3d(0.0, 0.0, 1.0),
                                 BpxVector3d(1.0, 0.0, 0.0),
                                 BpxVector3d(0.0, 1.0, 0.0));

    const BpxFFIntersectResult result =
        BpxFFIntersectAlgo::Intersect(planeA, planeB);

    EXPECT_NE(result.Kind, BpxIntersectKind::Coincident);
    EXPECT_TRUE(result.Curves.empty());
    EXPECT_TRUE(result.TouchPoints.empty());
}

TEST(FFIntersectTangential, FT04PlaneTangentToSphereGivesTouchPoint)
{
    const BpxSphereSurface sphere(BpxPoint3d(0.0, 0.0, 0.0), 5.0);
    const BpxPlaneSurface plane(BpxPoint3d(0.0, 0.0, 5.0),
                                BpxVector3d(1.0, 0.0, 0.0),
                                BpxVector3d(0.0, 1.0, 0.0));

    const BpxTolerance tolerance = BpxDefaultTolerance();
    const BpxFFIntersectResult result =
        BpxFFIntersectAlgo::Intersect(sphere, plane, tolerance);

    EXPECT_EQ(result.Status, BpxIntersectStatus::Ok);
    EXPECT_EQ(result.Kind, BpxIntersectKind::Tangential);
    ASSERT_FALSE(result.TouchPoints.empty());

    const BpxPoint3d& touch = result.TouchPoints.front();

    EXPECT_NEAR(touch.Z(), 5.0, 1e-3);
    EXPECT_NEAR(std::sqrt(touch.X() * touch.X() + touch.Y() * touch.Y()), 0.0, 1e-3);
    EXPECT_TRUE(OnSurface(sphere, touch, tolerance));
    EXPECT_TRUE(OnSurface(plane, touch, tolerance));
}

TEST(FFIntersectTangential, FT05ExternallyTangentSpheresGiveTouchPoint)
{
    const BpxSphereSurface sphereA(BpxPoint3d(0.0, 0.0, 0.0), 5.0);
    const BpxSphereSurface sphereB(BpxPoint3d(10.0, 0.0, 0.0), 5.0);

    const BpxTolerance tolerance = BpxDefaultTolerance();
    const BpxFFIntersectResult result =
        BpxFFIntersectAlgo::Intersect(sphereA, sphereB, tolerance);

    EXPECT_EQ(result.Status, BpxIntersectStatus::Ok);
    EXPECT_EQ(result.Kind, BpxIntersectKind::Tangential);
    ASSERT_FALSE(result.TouchPoints.empty());

    const BpxPoint3d& touch = result.TouchPoints.front();

    EXPECT_NEAR(touch.X(), 5.0, 1e-3);
    EXPECT_NEAR(touch.Y(), 0.0, 1e-3);
    EXPECT_NEAR(touch.Z(), 0.0, 1e-3);
}

TEST(FFIntersectTangential, FT06PlaneThroughSphereIsTransversal)
{
    const BpxSphereSurface sphere(BpxPoint3d(0.0, 0.0, 0.0), 5.0);
    const BpxPlaneSurface plane(BpxPoint3d(-5.0, -5.0, 0.0),
                                BpxVector3d(1.0, 0.0, 0.0),
                                BpxVector3d(0.0, 1.0, 0.0));

    const BpxTolerance tolerance = BpxDefaultTolerance();
    BpxFFIntersectOptions options;
    options.SeedSamplesPerDirection = 16;

    const BpxFFIntersectResult result =
        BpxFFIntersectAlgo::Intersect(sphere, plane, tolerance, options);

    EXPECT_EQ(result.Status, BpxIntersectStatus::Ok);
    EXPECT_EQ(result.Kind, BpxIntersectKind::Transversal);
    ASSERT_FALSE(result.Curves.empty());

    for (const BpxIntersectPolyline& curve : result.Curves)
    {
        EXPECT_TRUE(CurveOnBoth(curve, sphere, plane, tolerance));
    }
}

TEST(FFIntersectTangential, FT07TransversalOnlySkipsContourBranch)
{
    const BpxSphereSurface sphere(BpxPoint3d(0.0, 0.0, 0.0), 5.0);
    const BpxPlaneSurface plane(BpxPoint3d(0.0, 0.0, 5.0),
                                BpxVector3d(1.0, 0.0, 0.0),
                                BpxVector3d(0.0, 1.0, 0.0));

    BpxFFIntersectOptions options;
    options.Mode = BpxFFIntersectMode::TransversalOnly;

    const BpxFFIntersectResult result =
        BpxFFIntersectAlgo::Intersect(sphere, plane, BpxDefaultTolerance(),
                                      options);

    EXPECT_FALSE(result.UsedContour);
    EXPECT_TRUE(result.Curves.empty());
    EXPECT_TRUE(result.TouchPoints.empty());
}

TEST(FFIntersectTangential, FT09PlaneTangentToCylinderYieldsLine)
{
    const BpxCylinderSurface cylinder(BpxPoint3d(0.0, 0.0, 0.0),
                                      BpxVector3d(0.0, 0.0, 1.0), 2.0);
    // y = 2 的平面与 r = 2 的柱面沿一条直素线相切
    const BpxPlaneSurface plane(BpxPoint3d(0.0, 2.0, 0.0),
                                BpxVector3d(1.0, 0.0, 0.0),
                                BpxVector3d(0.0, 0.0, 1.0));

    const BpxTolerance tolerance = BpxDefaultTolerance();

    // 柱面的 v 名义域只有 1mm，等值线只能落在这条 1mm 高的带上；
    // 这不影响「相切成线」的判定，但曲线一定很短。
    const BpxFFIntersectResult result =
        BpxFFIntersectAlgo::Intersect(cylinder, plane, tolerance);

    EXPECT_EQ(result.Status, BpxIntersectStatus::Ok);
    EXPECT_EQ(result.Kind, BpxIntersectKind::Tangential);

    EXPECT_FALSE(result.Curves.empty()) << "tangent line not extracted";

    for (const BpxIntersectPolyline& curve : result.Curves)
    {
        EXPECT_TRUE(CurveOnBoth(curve, cylinder, plane, tolerance));

        for (const BpxPoint3d& point : curve.Points)
            EXPECT_NEAR(std::hypot(point.X(), point.Y()), 2.0, 1e-3);
    }
}

TEST(FFIntersectTangential, FT08IncludeTangentialDoesNotDuplicateCircle)
{
    const BpxSphereSurface sphere(BpxPoint3d(0.0, 0.0, 0.0), 5.0);
    const BpxPlaneSurface plane(BpxPoint3d(-5.0, -5.0, 0.0),
                                BpxVector3d(1.0, 0.0, 0.0),
                                BpxVector3d(0.0, 1.0, 0.0));

    BpxFFIntersectOptions options;
    options.Mode = BpxFFIntersectMode::IncludeTangential;
    options.SeedSamplesPerDirection = 16;

    const BpxTolerance tolerance = BpxDefaultTolerance();

    const BpxFFIntersectResult result =
        BpxFFIntersectAlgo::Intersect(sphere, plane, tolerance, options);

    EXPECT_EQ(result.Status, BpxIntersectStatus::Ok);
    EXPECT_TRUE(result.UsedContour);

    // 同一圈交线只能出现一次：任何两条曲线的中点之间不应重合
    for (std::size_t i = 0; i < result.Curves.size(); ++i)
    {
        for (std::size_t j = i + 1; j < result.Curves.size(); ++j)
        {
            const BpxPoint3d& a =
                result.Curves[i].Points[result.Curves[i].Points.size() / 2];
            const BpxPoint3d& b =
                result.Curves[j].Points[result.Curves[j].Points.size() / 2];

            EXPECT_GT(BpxNsMath::VectorBetween(a, b).Length(), 1e-3)
                << "duplicated circle from contour branch";
        }
    }
}
