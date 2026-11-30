#include "BpxMeshPredicates.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace bpx::mesh::detail
{
double Cross2(const Point2d& a, const Point2d& b, const Point2d& c)
{
    return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}

double SignedArea(const std::vector<Point2d>& polygon)
{
    double area2 = 0.0;
    for (std::size_t i = 0; i < polygon.size(); ++i)
    {
        const Point2d& a = polygon[i];
        const Point2d& b = polygon[(i + 1) % polygon.size()];
        area2 += a.x * b.y - b.x * a.y;
    }
    return 0.5 * area2;
}

bool PointInTriangle(const Point2d& p,
                     const Point2d& a,
                     const Point2d& b,
                     const Point2d& c,
                     double eps)
{
    const double c0 = Cross2(a, b, p);
    const double c1 = Cross2(b, c, p);
    const double c2 = Cross2(c, a, p);
    return c0 >= -eps && c1 >= -eps && c2 >= -eps;
}

bool PointOnSegment2d(const Point2d& p,
                      const Point2d& a,
                      const Point2d& b,
                      double eps)
{
    if (std::abs(Cross2(a, b, p)) > eps)
        return false;
    return p.x >= std::min(a.x, b.x) - eps && p.x <= std::max(a.x, b.x) + eps &&
           p.y >= std::min(a.y, b.y) - eps && p.y <= std::max(a.y, b.y) + eps;
}

int Orientation2d(const Point2d& a,
                  const Point2d& b,
                  const Point2d& c,
                  double eps)
{
    const double v = Cross2(a, b, c);
    return v > eps ? 1 : (v < -eps ? -1 : 0);
}

bool SegmentsIntersect(const Point2d& a,
                       const Point2d& b,
                       const Point2d& c,
                       const Point2d& d,
                       double eps)
{
    const int o1 = Orientation2d(a, b, c, eps);
    const int o2 = Orientation2d(a, b, d, eps);
    const int o3 = Orientation2d(c, d, a, eps);
    const int o4 = Orientation2d(c, d, b, eps);

    if (o1 * o2 < 0 && o3 * o4 < 0)
        return true;
    return (o1 == 0 && PointOnSegment2d(c, a, b, eps)) ||
           (o2 == 0 && PointOnSegment2d(d, a, b, eps)) ||
           (o3 == 0 && PointOnSegment2d(a, c, d, eps)) ||
           (o4 == 0 && PointOnSegment2d(b, c, d, eps));
}

double InCircle2d(const Point2d& a,
                  const Point2d& b,
                  const Point2d& c,
                  const Point2d& p)
{
    const double ax = a.x - p.x;
    const double ay = a.y - p.y;
    const double bx = b.x - p.x;
    const double by = b.y - p.y;
    const double cx = c.x - p.x;
    const double cy = c.y - p.y;

    const double a2 = ax * ax + ay * ay;
    const double b2 = bx * bx + by * by;
    const double c2 = cx * cx + cy * cy;

    return a2 * (bx * cy - by * cx) - b2 * (ax * cy - ay * cx) +
           c2 * (ax * by - ay * bx);
}

bool SegmentsProperlyCross(const Point2d& a,
                           const Point2d& b,
                           const Point2d& c,
                           const Point2d& d)
{
    const double o1 = Cross2(a, b, c);
    const double o2 = Cross2(a, b, d);
    const double o3 = Cross2(c, d, a);
    const double o4 = Cross2(c, d, b);

    return ((o1 > 0.0) != (o2 > 0.0)) && ((o3 > 0.0) != (o4 > 0.0));
}

bool IsSimplePolygon(const std::vector<Point2d>& p, double eps)
{
    const std::size_t n = p.size();
    for (std::size_t i = 0; i < n; ++i)
    {
        const std::size_t iNext = (i + 1) % n;
        if (std::hypot(p[i].x - p[iNext].x, p[i].y - p[iNext].y) <= eps)
            return false;

        for (std::size_t j = i + 1; j < n; ++j)
        {
            const std::size_t jNext = (j + 1) % n;
            if (i == j || iNext == j || jNext == i)
                continue;
            if (SegmentsIntersect(p[i], p[iNext], p[j], p[jNext], eps))
                return false;
        }
    }
    return true;
}

bool PointInRing(const std::vector<Point2d>& ring,
                 double x,
                 double y,
                 double eps)
{
    const std::size_t n = ring.size();
    if (n < 3)
        return false;

    bool inside = false;
    for (std::size_t i = 0, j = n - 1; i < n; j = i++)
    {
        const Point2d& a = ring[j];
        const Point2d& b = ring[i];

        // 边界优先：落在边上视为在环内，避免奇偶判定在边界上抖动。
        if (std::abs(Cross2(a, b, Point2d{x, y, 0})) <= eps &&
            x >= std::min(a.x, b.x) - eps && x <= std::max(a.x, b.x) + eps &&
            y >= std::min(a.y, b.y) - eps && y <= std::max(a.y, b.y) + eps)
            return true;

        const bool straddle = (b.y > y) != (a.y > y);
        if (!straddle)
            continue;

        const double denominator = b.y - a.y;
        if (!(std::abs(denominator) > 0.0))
            continue;

        const double crossingX =
            a.x + (y - a.y) * (b.x - a.x) / denominator;
        if (x < crossingX)
            inside = !inside;
    }
    return inside;
}

double LengthEpsilon(double scale)
{
    return std::max(scale * 1e-12,
                    std::numeric_limits<double>::denorm_min() * 1024.0);
}

double AreaEpsilon(double scale)
{
    return std::max(scale * scale * 1e-14,
                    std::numeric_limits<double>::denorm_min() * 1024.0);
}
}  // namespace bpx::mesh::detail
