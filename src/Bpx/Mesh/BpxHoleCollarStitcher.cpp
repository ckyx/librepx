/**
 * @file  BpxHoleCollarStitcher.cpp
 * @brief 孔周收口的两条闭环缝合实现
 * @ingroup Mesh
 */
#include "BpxHoleCollarStitcher.h"

#include "BpxPolygon2d.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace bpx::mesh
{
namespace
{
/// 三角形有向面积（逆时针为正）
double TriangleArea(const BpxPoint2d& a, const BpxPoint2d& b, const BpxPoint2d& c)
{
    return 0.5 * ((b.U() - a.U()) * (c.V() - a.V()) -
                  (c.U() - a.U()) * (b.V() - a.V()));
}

/// 把角度折算到 [0, 2π)
double WrapAngle(double angle)
{
    constexpr double kTwoPi = 6.283185307179586;

    while (angle < 0.0)
    {
        angle += kTwoPi;
    }

    while (angle >= kTwoPi)
    {
        angle -= kTwoPi;
    }

    return angle;
}

/**
 * @brief 按"绕孔心转过的角度"给环参数化
 *
 * 孔周环带是绕孔心的一个环，用转角做参数比周长参数稳：斜孔（窗口斜面）沿
 * 周长的方向与阶梯环的方向会漂移，按周长配对会在漂移处翻出负面积三角形；
 * 按转角配对则始终是"沿同一条射线由外向内"，不会翻。
 *
 * @param refAngle 全局参考射线角。两条环必须用同一个参考角，否则起点错位，
 *                 会出现"顶栏顶点配到孔底顶点"这种跨半个窗口的错误配对。
 * @return 长度 n+1 的单调数组，末项 1.0；环退化（转角总量为 0）全 0
 */
std::vector<double> AngularParams(const std::vector<BpxPoint2d>& loop,
                                  double centerU,
                                  double centerV,
                                  double refAngle)
{
    const std::size_t count = loop.size();
    std::vector<double> params(count + 1, 0.0);

    if (count == 0)
    {
        return params;
    }

    double accumulated = 0.0;
    double previous = 0.0;

    for (std::size_t i = 0; i < count; ++i)
    {
        const double absolute =
            std::atan2(loop[i].V() - centerV, loop[i].U() - centerU);

        if (i == 0)
        {
            accumulated = WrapAngle(absolute - refAngle);
        }
        else
        {
            accumulated += WrapAngle(absolute - previous);
        }

        previous = absolute;
        params[i] = accumulated;
    }

    // 补上"末点回到首点"的那一段转角，再归一化到 [0, 1]
    const double total = accumulated + WrapAngle(refAngle - previous);

    if (!(total > 0.0))
    {
        return std::vector<double>(count + 1, 0.0);
    }

    for (std::size_t i = 0; i < count; ++i)
    {
        params[i] /= total;
    }

    params[count] = 1.0;
    return params;
}

/// 把环旋转到"首点最接近参考射线"的位置，两条环才从同一条射线开始配对
void RotateToReference(std::vector<BpxPoint2d>& loop,
                       std::vector<std::uint32_t>& ids,
                       double centerU,
                       double centerV,
                       double refAngle)
{
    const std::size_t count = loop.size();

    if (count < 2)
    {
        return;
    }

    std::size_t best = 0;
    double bestGap = 0.0;

    for (std::size_t i = 0; i < count; ++i)
    {
        const double gap = WrapAngle(std::atan2(loop[i].V() - centerV,
                                                loop[i].U() - centerU) - refAngle);

        if (i == 0 || gap < bestGap)
        {
            best = i;
            bestGap = gap;
        }
    }

    if (best == 0)
    {
        return;
    }

    std::rotate(loop.begin(), loop.begin() + static_cast<std::ptrdiff_t>(best), loop.end());
    std::rotate(ids.begin(), ids.begin() + static_cast<std::ptrdiff_t>(best), ids.end());
}
}  // namespace

bool BpxHoleCollarStitcher::Stitch(
    const Loop& outer,
    const Loop& inner,
    std::vector<std::array<std::uint32_t, 3>>& triangles)
{
    m_Error.clear();
    triangles.clear();

    const std::size_t outerCount = outer.Size();
    const std::size_t innerCount = inner.Size();

    if (outerCount < 3 || innerCount < 3 || outer.Positions.size() != outerCount ||
        inner.Positions.size() != innerCount)
    {
        m_Error = "loop too small";
        return false;
    }

    // 两条环统一成逆时针，缝合规则才与三角形绕序一致
    std::vector<BpxPoint2d> outerPositions = outer.Positions;
    std::vector<BpxPoint2d> innerPositions = inner.Positions;
    std::vector<std::uint32_t> outerIds = outer.NodeIds;
    std::vector<std::uint32_t> innerIds = inner.NodeIds;

    if (!BpxMath::IsCounterClockwise(outerPositions))
    {
        BpxMath::ReverseLoop(outerPositions);
        std::reverse(outerIds.begin(), outerIds.end());
    }

    if (!BpxMath::IsCounterClockwise(innerPositions))
    {
        BpxMath::ReverseLoop(innerPositions);
        std::reverse(innerIds.begin(), innerIds.end());
    }

    // 孔心 = 内环顶点平均值
    double centerU = 0.0;
    double centerV = 0.0;

    for (const BpxPoint2d& point : innerPositions)
    {
        centerU += point.U();
        centerV += point.V();
    }

    centerU /= static_cast<double>(innerCount);
    centerV /= static_cast<double>(innerCount);

    // 全局参考射线：内环首点方向。外环旋转到该方向，两条环从同一条射线起步
    const double refAngle =
        std::atan2(innerPositions[0].V() - centerV, innerPositions[0].U() - centerU);

    RotateToReference(outerPositions, outerIds, centerU, centerV, refAngle);

    const std::vector<double> outerParam =
        AngularParams(outerPositions, centerU, centerV, refAngle);
    const std::vector<double> innerParam =
        AngularParams(innerPositions, centerU, centerV, refAngle);

    if (outerParam.size() != outerCount + 1 || innerParam.size() != innerCount + 1)
    {
        m_Error = "param size mismatch";
        return false;
    }

    // 两环的转角参数必须都是从同一方向起算的单调序列，否则配对无意义
    for (std::size_t i = 1; i < outerCount; ++i)
    {
        if (outerParam[i] < outerParam[i - 1])
        {
            m_Error = "outer loop not star shaped";
            return false;
        }
    }

    for (std::size_t i = 1; i < innerCount; ++i)
    {
        if (innerParam[i] < innerParam[i - 1])
        {
            m_Error = "inner loop not star shaped";
            return false;
        }
    }

    triangles.reserve(outerCount + innerCount);

    std::size_t a = 0;
    std::size_t b = 0;
    std::size_t guard = 0;

    while (a < outerCount || b < innerCount)
    {
        if (++guard > outerCount + innerCount + 8)
        {
            m_Error = "stitch did not terminate";
            triangles.clear();
            return false;
        }

        const double nextOuter = (a < outerCount) ? outerParam[a + 1] : 1.0;
        const double nextInner = (b < innerCount) ? innerParam[b + 1] : 1.0;

        // 两个候选：推进外环发 (o0,o1,h)，推进内环发 (o,h1,h0)。
        // 优先取"形状可用（面积为正）"的那个；都能用时按转角增量小的推进，
        // 保证缝合宽度沿周长均匀。真实数据里孔会贴到某一行格线上，环带局部
        // 厚度趋零，光看转角会翻出负面积三角形，所以面积是硬条件。
        const std::size_t o0 = a % outerCount;
        const std::size_t o1 = (a + 1) % outerCount;
        const std::size_t h0 = b % innerCount;
        const std::size_t h1 = (b + 1) % innerCount;

        const double areaOuter = TriangleArea(outerPositions[o0], outerPositions[o1],
                                              innerPositions[h0]);
        const double areaInner = TriangleArea(outerPositions[o0], innerPositions[h1],
                                              innerPositions[h0]);

        bool advanceOuter = false;

        if (a >= outerCount)
        {
            advanceOuter = false;
        }
        else if (b >= innerCount)
        {
            advanceOuter = true;
        }
        else if (areaOuter > 0.0 && areaInner <= 0.0)
        {
            advanceOuter = true;
        }
        else if (areaInner > 0.0 && areaOuter <= 0.0)
        {
            advanceOuter = false;
        }
        else if (areaOuter <= 0.0 && areaInner <= 0.0)
        {
            advanceOuter = areaOuter >= areaInner;
        }
        else
        {
            advanceOuter = nextOuter <= nextInner;
        }

        if (advanceOuter)
        {
            const std::size_t o0 = a % outerCount;
            const std::size_t o1 = (a + 1) % outerCount;
            const std::size_t h = b % innerCount;

            if (outerIds[o0] != outerIds[o1] && outerIds[o0] != innerIds[h] &&
                outerIds[o1] != innerIds[h])
            {
                triangles.push_back({outerIds[o0], outerIds[o1], innerIds[h]});
            }

            ++a;
        }
        else
        {
            const std::size_t o = a % outerCount;
            const std::size_t h0 = b % innerCount;
            const std::size_t h1 = (b + 1) % innerCount;

            if (innerIds[h0] != innerIds[h1] && outerIds[o] != innerIds[h0] &&
                outerIds[o] != innerIds[h1])
            {
                triangles.push_back({outerIds[o], innerIds[h1], innerIds[h0]});
            }

            ++b;
        }
    }

    if (triangles.size() < 3)
    {
        m_Error = "no triangle emitted";
        triangles.clear();
        return false;
    }

    std::unordered_map<std::uint32_t, BpxPoint2d> positions;
    positions.reserve(outerCount + innerCount);

    for (std::size_t i = 0; i < outerCount; ++i)
    {
        positions.emplace(outerIds[i], outerPositions[i]);
    }

    for (std::size_t i = 0; i < innerCount; ++i)
    {
        positions.emplace(innerIds[i], innerPositions[i]);
    }

    const double expectedArea = std::fabs(BpxMath::SignedArea(outerPositions)) -
                                std::fabs(BpxMath::SignedArea(innerPositions));

    if (!Validate(positions, expectedArea, triangles))
    {
        triangles.clear();
        return false;
    }

    return true;
}

bool BpxHoleCollarStitcher::Validate(
    const std::unordered_map<std::uint32_t, BpxPoint2d>& positions,
    double expectedArea,
    const std::vector<std::array<std::uint32_t, 3>>& triangles)
{
    if (!(expectedArea > 0.0))
    {
        m_Error = "inner loop larger than outer";
        return false;
    }

    double totalArea = 0.0;

    for (const std::array<std::uint32_t, 3>& triangle : triangles)
    {
        const auto it0 = positions.find(triangle[0]);
        const auto it1 = positions.find(triangle[1]);
        const auto it2 = positions.find(triangle[2]);

        if (it0 == positions.end() || it1 == positions.end() || it2 == positions.end())
        {
            m_Error = "triangle refers to unknown node";
            return false;
        }

        const double area = TriangleArea(it0->second, it1->second, it2->second);

        // 环带局部厚度趋零时会出微小的负面积三角形，按环带面积的量级给一点噪声余量
        if (area < -1e-6 * expectedArea)
        {
            char text[192];
            std::snprintf(text, sizeof(text),
                          "inverted tri area=%.3g a=(%.3f,%.3f) b=(%.3f,%.3f) "
                          "c=(%.3f,%.3f)",
                          area, it0->second.U(), it0->second.V(),
                          it1->second.U(), it1->second.V(),
                          it2->second.U(), it2->second.V());
            m_Error = text;
            return false;
        }

        totalArea += area;
    }

    const double tolerance = 0.02 * expectedArea;

    if (std::fabs(totalArea - expectedArea) > tolerance)
    {
        char text[128];
        std::snprintf(text, sizeof(text), "stitched area %.4g != collar %.4g",
                      totalArea, expectedArea);
        m_Error = text;
        return false;
    }

    return true;
}

}  // namespace bpx::mesh
