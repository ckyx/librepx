/**
 * @file    test_BpxIntersectPairAlgo.cpp
 * @brief   P5 用例：面配对剔除、热启动投影、诊断字段（PA / PS）
 * @ingroup Tests
 *
 * @details
 *   P5 的目标不是「多算出交线」，而是「少算不该算的」：
 *   1. 配对阶段要把不可能相交的面片对剔掉，同时**不能误杀**容差内接触的对；
 *   2. 步进阶段用上一步参数热启动，结果必须与不热启动时一致（只许更快）；
 *   3. 诊断字段要能把「种子为什么只剩这么几个」解释清楚。
 */
#include "BpxIntersectPairAlgo.h"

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
#include "BpxIntersectSupportAlgo.h"
#include "BpxFFIntersectAlgo.h"
#include "BpxHandle.h"
#include "BpxMath.h"
#include "BpxPlaneSurface.h"
#include "BpxSphereSurface.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

namespace
{
/// 造一个只用于配对的正方体盒
BpxSurfacePatchBox MakeBox(double xMin, double xMax,
                           double yMin, double yMax,
                           double zMin, double zMax)
{
    BpxSurfacePatchBox box;
    box.Min = BpxPoint3d(xMin, yMin, zMin);
    box.Max = BpxPoint3d(xMax, yMax, zMax);
    box.Valid = true;
    return box;
}

/// 配对结果里是否含有 (a, b) 这一对
bool HasPair(const BpxIntersectPairResult& result, std::size_t a, std::size_t b)
{
    const std::size_t low = std::min(a, b);
    const std::size_t high = std::max(a, b);

    for (const BpxIntersectPair& pair : result.Pairs)
    {
        if (pair.First == low && pair.Second == high)
            return true;
    }

    return false;
}
}  // namespace

TEST(IntersectPair, PA01OverlappingBoxesArePaired)
{
    std::vector<BpxSurfacePatchBox> boxes;
    boxes.push_back(MakeBox(0.0, 2.0, 0.0, 2.0, 0.0, 2.0));
    boxes.push_back(MakeBox(1.0, 3.0, 1.0, 3.0, 1.0, 3.0));

    const BpxIntersectPairResult result = BpxIntersectPairAlgo::Compute(boxes);

    ASSERT_EQ(result.Pairs.size(), 1u);
    EXPECT_TRUE(HasPair(result, 0, 1));
    EXPECT_EQ(result.BoxCount, 2u);
    EXPECT_EQ(result.CandidateCount, 1u);
    EXPECT_EQ(result.RejectedCount, 0u);
}

TEST(IntersectPair, PA02SeparatedBoxesAreNotPaired)
{
    std::vector<BpxSurfacePatchBox> boxes;
    boxes.push_back(MakeBox(0.0, 1.0, 0.0, 1.0, 0.0, 1.0));
    boxes.push_back(MakeBox(5.0, 6.0, 0.0, 1.0, 0.0, 1.0));
    boxes.push_back(MakeBox(0.0, 1.0, 5.0, 6.0, 0.0, 1.0));  // X 重叠、Y 分离
    boxes.push_back(MakeBox(0.0, 1.0, 0.0, 1.0, 5.0, 6.0));  // X/Y 重叠、Z 分离

    const BpxIntersectPairResult result = BpxIntersectPairAlgo::Compute(boxes);

    EXPECT_TRUE(result.Pairs.empty());
    // 后两个盒在 X 上确实有重叠，所以被 Y/Z 判据剔除：证明扫掠不是只按 X
    EXPECT_GE(result.RejectedCount, 2u);
    EXPECT_EQ(result.CandidateCount,
              result.Pairs.size() + result.RejectedCount);
}

TEST(IntersectPair, PA03MarginBridgesTouchingBoxes)
{
    std::vector<BpxSurfacePatchBox> boxes;
    boxes.push_back(MakeBox(0.0, 1.0, 0.0, 1.0, 0.0, 1.0));
    boxes.push_back(MakeBox(1.5, 2.5, 0.0, 1.0, 0.0, 1.0));

    EXPECT_TRUE(BpxIntersectPairAlgo::Compute(boxes).Pairs.empty());

    BpxIntersectPairOptions options;
    options.Margin = 0.6;

    const BpxIntersectPairResult result = BpxIntersectPairAlgo::Compute(boxes, options);
    ASSERT_EQ(result.Pairs.size(), 1u);
    EXPECT_TRUE(HasPair(result, 0, 1));
}

TEST(IntersectPair, PA04InvalidBoxIsCountedAndSkipped)
{
    std::vector<BpxSurfacePatchBox> boxes;
    boxes.push_back(MakeBox(0.0, 1.0, 0.0, 1.0, 0.0, 1.0));
    boxes.push_back(BpxSurfacePatchBox{});  // 无效：Valid == false
    boxes.push_back(MakeBox(0.2, 1.2, 0.2, 1.2, 0.2, 1.2));

    const BpxIntersectPairResult result = BpxIntersectPairAlgo::Compute(boxes);

    EXPECT_EQ(result.InvalidCount, 1u);
    EXPECT_EQ(result.Pairs.size(), 1u);
    EXPECT_TRUE(HasPair(result, 0, 2));
}

TEST(IntersectPair, PA05MaxPairsTruncates)
{
    std::vector<BpxSurfacePatchBox> boxes(4, MakeBox(0.0, 1.0, 0.0, 1.0, 0.0, 1.0));

    BpxIntersectPairOptions options;
    options.MaxPairs = 3;

    const BpxIntersectPairResult result = BpxIntersectPairAlgo::Compute(boxes, options);

    EXPECT_EQ(result.Pairs.size(), 3u);
    EXPECT_TRUE(result.Truncated);
}

TEST(IntersectPair, PA06PatchOverloadPairsIntersectingPlanes)
{
    const BpxHandle<BpxSurface3d> first =
        BpxMakeHandle<BpxPlaneSurface>(BpxPoint3d(0.0, 0.0, 0.0),
                                       BpxVector3d(1.0, 0.0, 0.0),
                                       BpxVector3d(0.0, 1.0, 0.0));

    const BpxHandle<BpxSurface3d> second =
        BpxMakeHandle<BpxPlaneSurface>(BpxPoint3d(1.0, 0.0, 0.0),
                                       BpxVector3d(1.0, 0.0, 0.0),
                                       BpxVector3d(0.0, 0.0, 1.0));

    // 第三个：远离前面两张，不该被配对
    const BpxHandle<BpxSurface3d> far =
        BpxMakeHandle<BpxPlaneSurface>(BpxPoint3d(100.0, 100.0, 100.0),
                                       BpxVector3d(1.0, 0.0, 0.0),
                                       BpxVector3d(0.0, 1.0, 0.0));

    std::vector<BpxSurfacePatch> patches;
    patches.push_back(BpxIntersectSupportAlgo::PatchFromDomain(first));
    patches.push_back(BpxIntersectSupportAlgo::PatchFromDomain(second));
    patches.push_back(BpxIntersectSupportAlgo::PatchFromDomain(far));

    const BpxIntersectPairResult result = BpxIntersectPairAlgo::Compute(patches);

    ASSERT_EQ(result.Pairs.size(), 1u);
    EXPECT_TRUE(HasPair(result, 0, 1));
}

TEST(IntersectPair, PS01WarmStartMatchesColdProjection)
{
    const BpxHandle<BpxSurface3d> sphere = BpxMakeHandle<BpxSphereSurface>(
        BpxPoint3d(0.0, 0.0, 0.0), 5.0);

    const BpxPoint3d point(1.0, 2.0, 4.0);

    const BpxSurfacePointProjection cold =
        BpxIntersectSupportAlgo::ProjectPoint(*sphere, point);

    // 用一个不算离谱的初值热启动：结果必须落在同一个垂足上
    const BpxSurfacePointProjection warm =
        BpxIntersectSupportAlgo::ProjectPoint(*sphere, point, 0.4, 0.6);

    ASSERT_TRUE(cold.Valid);
    ASSERT_TRUE(warm.Valid);

    EXPECT_NEAR(cold.Distance, warm.Distance, 1e-6);
    EXPECT_NEAR(cold.Point.X(), warm.Point.X(), 1e-6);
    EXPECT_NEAR(cold.Point.Y(), warm.Point.Y(), 1e-6);
    EXPECT_NEAR(cold.Point.Z(), warm.Point.Z(), 1e-6);
}

TEST(IntersectPair, PS02WarmStartFallsBackOnInvalidGuess)
{
    const BpxHandle<BpxSurface3d> sphere = BpxMakeHandle<BpxSphereSurface>(
        BpxPoint3d(0.0, 0.0, 0.0), 5.0);

    const BpxPoint3d point(1.0, 2.0, 4.0);

    const BpxSurfacePointProjection cold =
        BpxIntersectSupportAlgo::ProjectPoint(*sphere, point);

    const BpxSurfacePointProjection fallback =
        BpxIntersectSupportAlgo::ProjectPoint(*sphere, point,
                                     std::nan(""), std::nan(""));

    ASSERT_TRUE(fallback.Valid);
    EXPECT_NEAR(cold.Distance, fallback.Distance, 1e-9);
}

TEST(IntersectPair, PS03DiagnosticsExplainSeedFunnel)
{
    // 球心在原点、半径 5，穿过球心的平面：交线是大圆，种子应该很多
    const BpxHandle<BpxSurface3d> sphere = BpxMakeHandle<BpxSphereSurface>(
        BpxPoint3d(0.0, 0.0, 0.0), 5.0);

    const BpxPlaneSurface plane(BpxPoint3d(0.0, 0.0, 0.0),
                                BpxVector3d(1.0, 0.0, 0.0),
                                BpxVector3d(0.0, 1.0, 0.0));

    const BpxFFIntersectResult result =
        BpxFFIntersectAlgo::Intersect(*sphere, plane);

    ASSERT_EQ(result.Status, BpxIntersectStatus::Ok);
    EXPECT_GT(result.SeedCount, 0);
    // 漏斗必须自洽：命中数 = 留下的种子 + 被丢掉的种子
    EXPECT_GE(result.SeedCandidates, result.SeedCount);
    EXPECT_EQ(result.SeedCandidates,
              result.SeedCount + result.RejectedSeeds);
    EXPECT_GT(result.MarchSteps, 0);
}
