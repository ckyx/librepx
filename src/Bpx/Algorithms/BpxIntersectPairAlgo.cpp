/**
 * @file    BpxIntersectPairAlgo.cpp
 * @brief   面配对实现：沿最长轴扫掠 + 三向重叠判定
 * @ingroup Algorithms
 */
#include "BpxIntersectPairAlgo.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include "BpxNs.h"

namespace BpxNsAlgorithms
{

namespace
{
/// 采样段数下限：再少盒会失真到连相邻面都判不出来
constexpr int kMinimumSamplesPerDirection = 4;

/// 两个盒在某轴上的重叠判定（两段区间按 margin 外扩后求交）
bool OverlapOnAxis(double aMin, double aMax, double bMin, double bMax, double margin)
{
    return aMin - margin <= bMax && aMax + margin >= bMin;
}

/// 三向重叠判定
bool BoxesOverlap(const BpxSurfacePatchBox& a,
                  const BpxSurfacePatchBox& b,
                  double margin)
{
    return OverlapOnAxis(a.Min.X(), a.Max.X(), b.Min.X(), b.Max.X(), margin)
        && OverlapOnAxis(a.Min.Y(), a.Max.Y(), b.Min.Y(), b.Max.Y(), margin)
        && OverlapOnAxis(a.Min.Z(), a.Max.Z(), b.Min.Z(), b.Max.Z(), margin);
}
}  // namespace

BpxIntersectPairResult BpxIntersectPairAlgo::Compute(
    const std::vector<BpxSurfacePatchBox>& boxes,
    const BpxIntersectPairOptions& options)
{
    BpxIntersectPairResult result;
    result.BoxCount = boxes.size();

    if (boxes.size() < 2)
    {
        for (const BpxSurfacePatchBox& box : boxes)
        {
            if (!box.Valid)
                ++result.InvalidCount;
        }

        return result;
    }

    const double margin = std::isfinite(options.Margin) && options.Margin > 0.0
        ? options.Margin : 0.0;

    // 只对有效盒排序：无效盒不参与配对，只计数
    std::vector<std::size_t> order;
    order.reserve(boxes.size());

    for (std::size_t i = 0; i < boxes.size(); ++i)
    {
        if (!boxes[i].Valid)
        {
            ++result.InvalidCount;
            continue;
        }

        order.push_back(i);
    }

    if (order.size() < 2)
        return result;

    std::sort(order.begin(), order.end(),
              [&boxes](std::size_t a, std::size_t b)
              {
                  return boxes[a].Min.X() < boxes[b].Min.X();
              });

    for (std::size_t i = 0; i + 1 < order.size(); ++i)
    {
        const BpxSurfacePatchBox& current = boxes[order[i]];

        for (std::size_t j = i + 1; j < order.size(); ++j)
        {
            const BpxSurfacePatchBox& candidate = boxes[order[j]];

            // 扫掠：后续盒的起点已经越过当前盒的终点（含 margin），可以停
            if (candidate.Min.X() - margin > current.Max.X() + margin)
                break;

            ++result.CandidateCount;

            if (!BoxesOverlap(current, candidate, margin))
            {
                ++result.RejectedCount;
                continue;
            }

            BpxIntersectPair pair;
            pair.First = std::min(order[i], order[j]);
            pair.Second = std::max(order[i], order[j]);

            result.Pairs.push_back(pair);

            if (options.MaxPairs > 0 && result.Pairs.size() >= options.MaxPairs)
            {
                result.Truncated = true;
                return result;
            }
        }
    }

    return result;
}

BpxIntersectPairResult BpxIntersectPairAlgo::Compute(
    const std::vector<BpxSurfacePatch>& patches,
    const BpxIntersectPairOptions& options)
{
    const int samples = std::max(kMinimumSamplesPerDirection,
                                 options.SamplesPerDirection);

    std::vector<BpxSurfacePatchBox> boxes;
    boxes.reserve(patches.size());

    for (const BpxSurfacePatch& patch : patches)
        boxes.push_back(BpxIntersectSupportAlgo::PatchBox(patch, samples));

    return BpxIntersectPairAlgo::Compute(boxes, options);
}
}  // namespace BpxNsAlgorithms

