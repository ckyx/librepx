/**
 * @file    test_BpxIntersectAlgo.cpp
 * @brief   求交算法用例：线线（LL）/ 线面（LF）/ 面面（FF）
 * @ingroup Tests
 *
 * @details
 *   解析分支逐条对拍闭式解，数值分支（圆环面）核对根的数量、位置与「解确实
 *   在曲面上」；面面求交只断言工程可用的性质：点列落在两张曲面上、能覆盖
 *   预期范围、闭合轮廓闭合。刻意不断言点的具体数值——追踪起点与步长由
 *   包围盒对角线决定，钉死坐标会让后期换步长策略时全是误报。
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
#include "BpxLFIntersectAlgo.h"
#include "BpxLLIntersectAlgo.h"
#include "BpxLine3d.h"
#include "BpxPlaneSurface.h"
#include "BpxPoint3d.h"
#include "BpxSphereSurface.h"
#include "BpxTorusSurface.h"
#include "BpxVector3d.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace
{
constexpr double kPi = 3.141592653589793238462643383279502884;

const BpxTolerance kTolerance = BpxDefaultTolerance();

/// 点到平面（由基点与单位法向定义）的有符号距离
double SignedPlaneDistance(const BpxPoint3d& point,
                           const BpxPoint3d& planeOrigin,
                           const BpxVector3d& planeNormal)
{
    const BpxVector3d offset =
        BpxVector3d(point.X() - planeOrigin.X(),
                    point.Y() - planeOrigin.Y(),
                    point.Z() - planeOrigin.Z());

    return offset.X() * planeNormal.X() +
           offset.Y() * planeNormal.Y() +
           offset.Z() * planeNormal.Z();
}

/// 点到轴（过 axisOrigin、方向 axis）的径向距离
double RadialDistance(const BpxPoint3d& point,
                      const BpxPoint3d& axisOrigin,
                      const BpxVector3d& axis)
{
    const BpxVector3d offset = BpxVector3d(point.X() - axisOrigin.X(),
                                           point.Y() - axisOrigin.Y(),
                                           point.Z() - axisOrigin.Z());

    const double axial = offset.X() * axis.X() +
                         offset.Y() * axis.Y() +
                         offset.Z() * axis.Z();

    const BpxVector3d radial(offset.X() - axial * axis.X(),
                             offset.Y() - axial * axis.Y(),
                             offset.Z() - axial * axis.Z());

    return radial.Length();
}
}  // namespace

// ---------------------------------------------------------------- 线线求交

TEST(LLIntersect, CrossingLinesReportExactPoint)
{
    BpxLine3d first(BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(1.0, 0.0, 0.0));
    BpxLine3d second(BpxPoint3d(2.0, 3.0, 0.0), BpxVector3d(0.0, 1.0, 0.0));

    const BpxLLIntersectResult result =
        BpxLLIntersectAlgo::Intersect(first, second, kTolerance);

    ASSERT_EQ(result.Status, BpxIntersectStatus::Ok);
    EXPECT_NEAR(result.Point.X(), 2.0, 1e-12);
    EXPECT_NEAR(result.Point.Y(), 0.0, 1e-12);
    EXPECT_NEAR(result.Parameter1, 2.0, 1e-12);
    EXPECT_NEAR(result.Parameter2, -3.0, 1e-12);
    EXPECT_NEAR(result.Distance, 0.0, 1e-12);
}

TEST(LLIntersect, SkewLinesReportClosestPoints)
{
    BpxLine3d first(BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(1.0, 0.0, 0.0));
    BpxLine3d second(BpxPoint3d(0.0, 2.0, 1.0), BpxVector3d(0.0, 1.0, 0.0));

    const BpxLLIntersectResult result =
        BpxLLIntersectAlgo::Intersect(first, second, kTolerance);

    EXPECT_EQ(result.Status, BpxIntersectStatus::NoIntersection);
    EXPECT_NEAR(result.Distance, 1.0, 1e-12);

    // 最近点对：x 轴上 y=z=0 的点与 y 轴上 z=1 的点，距离恰好 1
    EXPECT_NEAR(result.Point1.Z(), 0.0, 1e-12);
    EXPECT_NEAR(result.Point2.Z(), 1.0, 1e-12);
}

TEST(LLIntersect, ParallelLinesSeparated)
{
    BpxLine3d first(BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(1.0, 0.0, 0.0));
    BpxLine3d second(BpxPoint3d(0.0, 5.0, 0.0), BpxVector3d(2.0, 0.0, 0.0));

    const BpxLLIntersectResult result =
        BpxLLIntersectAlgo::Intersect(first, second, kTolerance);

    EXPECT_EQ(result.Status, BpxIntersectStatus::Parallel);
    EXPECT_NEAR(result.Distance, 5.0, 1e-12);
}

TEST(LLIntersect, CoincidentLines)
{
    BpxLine3d first(BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(1.0, 0.0, 0.0));
    BpxLine3d second(BpxPoint3d(3.0, 0.0, 0.0), BpxVector3d(-2.0, 0.0, 0.0));

    const BpxLLIntersectResult result =
        BpxLLIntersectAlgo::Intersect(first, second, kTolerance);

    EXPECT_EQ(result.Status, BpxIntersectStatus::Coincident);
    EXPECT_NEAR(result.Distance, 0.0, 1e-12);
}

TEST(LLIntersect, NonUnitDirectionsPreserveParameterMeaning)
{
    // 方向长度是 2 和 3：参数按各自方向定义，交点仍是 (2,0,0)
    BpxLine3d first(BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(2.0, 0.0, 0.0));
    BpxLine3d second(BpxPoint3d(2.0, 3.0, 0.0), BpxVector3d(0.0, 3.0, 0.0));

    const BpxLLIntersectResult result =
        BpxLLIntersectAlgo::Intersect(first, second, kTolerance);

    ASSERT_EQ(result.Status, BpxIntersectStatus::Ok);
    EXPECT_NEAR(result.Parameter1, 1.0, 1e-12);
    EXPECT_NEAR(result.Parameter2, -1.0, 1e-12);
    EXPECT_NEAR(result.Point.X(), 2.0, 1e-12);
}

// ---------------------------------------------------------------- 线面求交

TEST(LFIntersect, LineCrossesPlane)
{
    BpxPlaneSurface plane(BpxPoint3d(0.0, 0.0, 0.0),
                          BpxVector3d(1.0, 0.0, 0.0),
                          BpxVector3d(0.0, 1.0, 0.0));
    BpxLine3d line(BpxPoint3d(1.0, 2.0, -5.0), BpxVector3d(0.0, 0.0, 1.0));

    const BpxLFIntersectResult result =
        BpxLFIntersectAlgo::Intersect(line, plane, kTolerance);

    ASSERT_EQ(result.Status, BpxIntersectStatus::Ok);
    ASSERT_EQ(result.Hits.size(), std::size_t(1));
    EXPECT_NEAR(result.Hits[0].LineParameter, 5.0, 1e-12);
    EXPECT_NEAR(result.Hits[0].Point.Z(), 0.0, 1e-12);
    EXPECT_NEAR(result.Hits[0].U, 1.0, 1e-12);
    EXPECT_NEAR(result.Hits[0].V, 2.0, 1e-12);
}

TEST(LFIntersect, LineInsidePlaneIsCoincident)
{
    BpxPlaneSurface plane(BpxPoint3d(0.0, 0.0, 0.0),
                          BpxVector3d(1.0, 0.0, 0.0),
                          BpxVector3d(0.0, 1.0, 0.0));
    BpxLine3d line(BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(1.0, 1.0, 0.0));

    const BpxLFIntersectResult result =
        BpxLFIntersectAlgo::Intersect(line, plane, kTolerance);

    EXPECT_EQ(result.Status, BpxIntersectStatus::Coincident);
    EXPECT_TRUE(result.LineOnSurface);
}

TEST(LFIntersect, LineParallelAbovePlaneHasNoHit)
{
    BpxPlaneSurface plane(BpxPoint3d(0.0, 0.0, 0.0),
                          BpxVector3d(1.0, 0.0, 0.0),
                          BpxVector3d(0.0, 1.0, 0.0));
    BpxLine3d line(BpxPoint3d(0.0, 0.0, 1.0), BpxVector3d(1.0, 0.0, 0.0));

    const BpxLFIntersectResult result =
        BpxLFIntersectAlgo::Intersect(line, plane, kTolerance);

    EXPECT_EQ(result.Status, BpxIntersectStatus::Parallel);
    EXPECT_TRUE(result.Hits.empty());
}

TEST(LFIntersect, LineCutsCylinderTwice)
{
    BpxCylinderSurface cylinder(BpxPoint3d(0.0, 0.0, 0.0),
                                BpxVector3d(0.0, 0.0, 1.0),
                                2.0);
    BpxLine3d line(BpxPoint3d(0.0, 0.0, 5.0), BpxVector3d(1.0, 0.0, 0.0));

    const BpxLFIntersectResult result =
        BpxLFIntersectAlgo::Intersect(line, cylinder, kTolerance);

    ASSERT_EQ(result.Status, BpxIntersectStatus::Ok);
    ASSERT_EQ(result.Hits.size(), std::size_t(2));

    std::vector<double> parameters;
    for (const BpxLFIntersectHit& hit : result.Hits)
    {
        parameters.push_back(hit.LineParameter);
        EXPECT_NEAR(RadialDistance(hit.Point, BpxPoint3d(0.0, 0.0, 0.0),
                                   BpxVector3d(0.0, 0.0, 1.0)),
                    2.0, 1e-9);
        EXPECT_NEAR(hit.V, 5.0, 1e-9);
    }

    std::sort(parameters.begin(), parameters.end());
    EXPECT_NEAR(parameters[0], -2.0, 1e-12);
    EXPECT_NEAR(parameters[1], 2.0, 1e-12);
}

TEST(LFIntersect, LineTangentToCylinderYieldsSingleHit)
{
    BpxCylinderSurface cylinder(BpxPoint3d(0.0, 0.0, 0.0),
                                BpxVector3d(0.0, 0.0, 1.0),
                                2.0);
    BpxLine3d line(BpxPoint3d(0.0, 2.0, 5.0), BpxVector3d(1.0, 0.0, 0.0));

    const BpxLFIntersectResult result =
        BpxLFIntersectAlgo::Intersect(line, cylinder, kTolerance);

    ASSERT_EQ(result.Status, BpxIntersectStatus::Ok);
    ASSERT_EQ(result.Hits.size(), std::size_t(1));
    EXPECT_NEAR(result.Hits[0].Point.Y(), 2.0, 1e-9);
    EXPECT_NEAR(result.Hits[0].LineParameter, 0.0, 1e-9);
}

TEST(LFIntersect, LineMissesCylinder)
{
    BpxCylinderSurface cylinder(BpxPoint3d(0.0, 0.0, 0.0),
                                BpxVector3d(0.0, 0.0, 1.0),
                                2.0);
    BpxLine3d line(BpxPoint3d(0.0, 3.0, 5.0), BpxVector3d(1.0, 0.0, 0.0));

    const BpxLFIntersectResult result =
        BpxLFIntersectAlgo::Intersect(line, cylinder, kTolerance);

    EXPECT_EQ(result.Status, BpxIntersectStatus::NoIntersection);
    EXPECT_TRUE(result.Hits.empty());
}

TEST(LFIntersect, LineCutsSphereTwice)
{
    BpxSphereSurface sphere(BpxPoint3d(0.0, 0.0, 0.0), 3.0);
    BpxLine3d line(BpxPoint3d(0.0, 0.0, -5.0), BpxVector3d(0.0, 0.0, 1.0));

    const BpxLFIntersectResult result =
        BpxLFIntersectAlgo::Intersect(line, sphere, kTolerance);

    ASSERT_EQ(result.Status, BpxIntersectStatus::Ok);
    ASSERT_EQ(result.Hits.size(), std::size_t(2));

    for (const BpxLFIntersectHit& hit : result.Hits)
    {
        const double length = std::sqrt(hit.Point.X() * hit.Point.X() +
                                        hit.Point.Y() * hit.Point.Y() +
                                        hit.Point.Z() * hit.Point.Z());
        EXPECT_NEAR(length, 3.0, 1e-9);
    }
}

TEST(LFIntersect, NumericPathCutsTorusFourTimes)
{
    // 圆环（R = 5, r = 1）走数值分支：过环心的 x 轴依次穿过 4 个环面点
    BpxTorusSurface torus(BpxPoint3d(0.0, 0.0, 0.0),
                          BpxVector3d(0.0, 0.0, 1.0),
                          5.0,
                          1.0);
    BpxLine3d line(BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(1.0, 0.0, 0.0));

    const BpxLFIntersectResult result =
        BpxLFIntersectAlgo::Intersect(line, torus, kTolerance);

    ASSERT_EQ(result.Status, BpxIntersectStatus::Ok);
    EXPECT_EQ(result.Hits.size(), std::size_t(4));

    std::vector<double> parameters;
    for (const BpxLFIntersectHit& hit : result.Hits)
    {
        parameters.push_back(std::abs(hit.LineParameter));

        // 环面上的点到「管中心圆」的距离必须等于管半径 1
        const double radial = std::sqrt(hit.Point.X() * hit.Point.X() +
                                        hit.Point.Y() * hit.Point.Y());
        const double tubeDistance = std::hypot(radial - 5.0, hit.Point.Z());
        EXPECT_NEAR(tubeDistance, 1.0, 1e-6);
    }

    std::sort(parameters.begin(), parameters.end());
    EXPECT_NEAR(parameters[0], 4.0, 1e-5);
    EXPECT_NEAR(parameters[1], 4.0, 1e-5);
    EXPECT_NEAR(parameters[2], 6.0, 1e-5);
    EXPECT_NEAR(parameters[3], 6.0, 1e-5);
}

// ---------------------------------------------------------------- 面面求交

TEST(FFIntersect, TwoPlanesIntersectAlongLine)
{
    // 平面 A：z = 0，铺成 [-5,5]²；平面 B：x = 0，铺成 y、z 各 [-5,5]
    BpxPlaneSurface first(BpxPoint3d(-5.0, -5.0, 0.0),
                          BpxVector3d(10.0, 0.0, 0.0),
                          BpxVector3d(0.0, 10.0, 0.0));
    BpxPlaneSurface second(BpxPoint3d(0.0, -5.0, -5.0),
                           BpxVector3d(0.0, 10.0, 0.0),
                           BpxVector3d(0.0, 0.0, 10.0));

    const BpxFFIntersectResult result =
        BpxFFIntersectAlgo::Intersect(first, second, kTolerance);

    ASSERT_EQ(result.Status, BpxIntersectStatus::Ok);
    ASSERT_EQ(result.Curves.size(), std::size_t(1));
    EXPECT_GE(result.Curves[0].Points.size(), std::size_t(3));

    double minY = 1e30;
    double maxY = -1e30;

    for (const BpxPoint3d& point : result.Curves[0].Points)
    {
        EXPECT_NEAR(point.X(), 0.0, 1e-6);
        EXPECT_NEAR(point.Z(), 0.0, 1e-6);
        minY = std::min(minY, point.Y());
        maxY = std::max(maxY, point.Y());
    }

    // 追踪应覆盖 y 的大部分跨度（两端留半个步长的余量）
    EXPECT_LT(minY, -3.5);
    EXPECT_GT(maxY, 3.5);
}

TEST(FFIntersect, PlaneCutsCylinderAlongClosedCircle)
{
    // 圆柱 x²+y²=4（轴 +Z），平面 z = 0：交线是半径 2 的整圆
    BpxCylinderSurface cylinder(BpxPoint3d(0.0, 0.0, 0.0),
                                BpxVector3d(0.0, 0.0, 1.0),
                                2.0);
    BpxPlaneSurface plane(BpxPoint3d(-4.0, -4.0, 0.0),
                          BpxVector3d(8.0, 0.0, 0.0),
                          BpxVector3d(0.0, 8.0, 0.0));

    const BpxFFIntersectResult result =
        BpxFFIntersectAlgo::Intersect(cylinder, plane, kTolerance);

    ASSERT_EQ(result.Status, BpxIntersectStatus::Ok);
    ASSERT_FALSE(result.Curves.empty());

    // 取最长的一条（种子可能落在同一圆的不同位置，全部应落在同一圆上）
    std::size_t best = 0;
    for (std::size_t i = 1; i < result.Curves.size(); ++i)
    {
        if (result.Curves[i].Points.size() > result.Curves[best].Points.size())
            best = i;
    }

    const BpxIntersectPolyline& curve = result.Curves[best];

    EXPECT_GE(curve.Points.size(), std::size_t(8));

    double minAngle = 1e30;
    double maxAngle = -1e30;

    for (const BpxPoint3d& point : curve.Points)
    {
        EXPECT_NEAR(point.Z(), 0.0, 1e-6);
        EXPECT_NEAR(std::sqrt(point.X() * point.X() +
                              point.Y() * point.Y()),
                    2.0, 1e-6);

        const double angle = std::atan2(point.Y(), point.X());
        minAngle = std::min(minAngle, angle);
        maxAngle = std::max(maxAngle, angle);
    }

    // 整圆：追踪应绕行超过半个圆周（闭合时首尾相接）
    const double sweep = maxAngle - minAngle;
    EXPECT_GT(sweep, kPi);
}

TEST(FFIntersect, DisjointSurfacesReportNoIntersection)
{
    BpxPlaneSurface first(BpxPoint3d(-1.0, -1.0, 0.0),
                          BpxVector3d(2.0, 0.0, 0.0),
                          BpxVector3d(0.0, 2.0, 0.0));
    BpxPlaneSurface second(BpxPoint3d(-1.0, -1.0, 10.0),
                           BpxVector3d(2.0, 0.0, 0.0),
                           BpxVector3d(0.0, 2.0, 0.0));

    const BpxFFIntersectResult result =
        BpxFFIntersectAlgo::Intersect(first, second, kTolerance);

    EXPECT_EQ(result.Status, BpxIntersectStatus::NoIntersection);
    EXPECT_TRUE(result.Curves.empty());
}
