/**
 * @file  BpxPolygon2d.cpp
 * @brief 二维闭合折线纯几何算法实现
 * @ingroup Math
 */
#include "BpxPolygon2d.h"

#include <algorithm>
#include <cmath>
#include "BpxNs.h"

namespace BpxNsMath
{

namespace
{
/// 共线/重合判定容差，按环坐标量级缩放
double LoopTolerance(double a, double b)
{
    return 1e-12 * std::max(1.0, std::fabs(a) + std::fabs(b));
}
}  // namespace

double SignedArea(const std::vector<BpxPoint2d>& polygon) noexcept
{
    const std::size_t count = polygon.size();

    if (count < 3)
    {
        return 0.0;
    }

    double twice = 0.0;

    for (std::size_t i = 0; i < count; ++i)
    {
        const BpxPoint2d& a = polygon[i];
        const BpxPoint2d& b = polygon[(i + 1) % count];
        twice += a.U() * b.V() - b.U() * a.V();
    }

    return 0.5 * twice;
}

bool IsCounterClockwise(const std::vector<BpxPoint2d>& polygon) noexcept
{
    return SignedArea(polygon) > 0.0;
}

bool PointInside(const std::vector<BpxPoint2d>& polygon,
                 const BpxPoint2d& point) noexcept
{
    const std::size_t count = polygon.size();

    if (count < 3)
    {
        return false;
    }

    const double x = point.U();
    const double y = point.V();

    bool inside = false;

    for (std::size_t i = 0, j = count - 1; i < count; j = i++)
    {
        const double xi = polygon[i].U();
        const double yi = polygon[i].V();
        const double xj = polygon[j].U();
        const double yj = polygon[j].V();

        // 落在边上按内部处理（孔环与格线共线时很常见）
        const double cross = (x - xj) * (yi - yj) - (y - yj) * (xi - xj);

        if (std::fabs(cross) <= LoopTolerance(xi, yi) * (std::fabs(xi - xj) + std::fabs(yi - yj)))
        {
            const double minX = std::min(xi, xj);
            const double maxX = std::max(xi, xj);
            const double minY = std::min(yi, yj);
            const double maxY = std::max(yi, yj);

            if (x >= minX && x <= maxX && y >= minY && y <= maxY)
            {
                return true;
            }
        }

        if (((yi > y) != (yj > y)) &&
            (x < (xj - xi) * (y - yi) / (yj - yi) + xi))
        {
            inside = !inside;
        }
    }

    return inside;
}

bool SegmentsCross(const BpxPoint2d& a0,
                   const BpxPoint2d& a1,
                   const BpxPoint2d& b0,
                   const BpxPoint2d& b1) noexcept
{
    const double ax = a1.U() - a0.U();
    const double ay = a1.V() - a0.V();
    const double bx = b1.U() - b0.U();
    const double by = b1.V() - b0.V();

    const double denominator = ax * by - ay * bx;

    if (std::fabs(denominator) <= 1e-18)
    {
        return false;
    }

    const double ox = b0.U() - a0.U();
    const double oy = b0.V() - a0.V();

    const double t = (ox * by - oy * bx) / denominator;
    const double s = (ox * ay - oy * ax) / denominator;

    return t > 0.0 && t < 1.0 && s > 0.0 && s < 1.0;
}

std::vector<double> NormalizedPerimeterParams(
    const std::vector<BpxPoint2d>& polygon)
{
    const std::size_t count = polygon.size();
    std::vector<double> params;
    params.reserve(count + 1);
    params.push_back(0.0);

    if (count < 2)
    {
        params.push_back(1.0);
        return params;
    }

    std::vector<double> lengths(count, 0.0);
    double total = 0.0;

    for (std::size_t i = 0; i < count; ++i)
    {
        const BpxPoint2d& a = polygon[i];
        const BpxPoint2d& b = polygon[(i + 1) % count];

        lengths[i] = std::hypot(b.U() - a.U(), b.V() - a.V());
        total += lengths[i];
    }

    if (!(total > 0.0))
    {
        params.assign(count + 1, 0.0);
        params.back() = 1.0;
        return params;
    }

    double acc = 0.0;

    for (std::size_t i = 0; i < count; ++i)
    {
        acc += lengths[i];
        params.push_back(acc / total);
    }

    params.back() = 1.0;
    return params;
}

void ReverseLoop(std::vector<BpxPoint2d>& polygon) noexcept
{
    std::reverse(polygon.begin(), polygon.end());
}
}  // namespace BpxNsMath

