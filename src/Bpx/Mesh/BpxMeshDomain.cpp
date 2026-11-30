#include "BpxMeshDomain.h"

#include "BpxMeshPredicates.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace bpx::mesh::detail
{
namespace
{
double DistanceToSegment(double px,
                         double py,
                         const Point2d& a,
                         const Point2d& b)
{
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double denominator = dx * dx + dy * dy;

    if (!(denominator > 0.0))
        return std::hypot(px - a.x, py - a.y);

    const double t = std::max(
        0.0, std::min(1.0, ((px - a.x) * dx + (py - a.y) * dy) / denominator));

    return std::hypot(px - (a.x + t * dx), py - (a.y + t * dy));
}

void AddSortedUnique(std::vector<double>& values, double value, double eps)
{
    for (double existing : values)
    {
        if (std::abs(existing - value) <= eps)
            return;
    }

    values.push_back(value);
}
}  // namespace

double RingScale(const std::vector<Point2d>& ring)
{
    if (ring.empty())
        return 0.0;

    double minU = ring.front().x;
    double maxU = minU;
    double minV = ring.front().y;
    double maxV = minV;

    for (const Point2d& point : ring)
    {
        minU = std::min(minU, point.x);
        maxU = std::max(maxU, point.x);
        minV = std::min(minV, point.y);
        maxV = std::max(maxV, point.y);
    }

    return std::max(maxU - minU, maxV - minV);
}

bool IsAxisAlignedRectangle(const std::vector<Point2d>& ring,
                            double eps,
                            std::vector<double>& us,
                            std::vector<double>& vs)
{
    us.clear();
    vs.clear();

    if (ring.size() < 4 || !(eps > 0.0))
        return false;

    double minU = ring.front().x;
    double maxU = minU;
    double minV = ring.front().y;
    double maxV = minV;

    for (const Point2d& point : ring)
    {
        minU = std::min(minU, point.x);
        maxU = std::max(maxU, point.x);
        minV = std::min(minV, point.y);
        maxV = std::max(maxV, point.y);
    }

    if (!(maxU - minU > eps) || !(maxV - minV > eps))
        return false;

    for (const Point2d& point : ring)
    {
        const bool onU = std::abs(point.x - minU) <= eps ||
                         std::abs(point.x - maxU) <= eps;
        const bool onV = std::abs(point.y - minV) <= eps ||
                         std::abs(point.y - maxV) <= eps;

        if (!onU && !onV)
            return false;

        AddSortedUnique(us, point.x, eps);
        AddSortedUnique(vs, point.y, eps);
    }

    std::sort(us.begin(), us.end());
    std::sort(vs.begin(), vs.end());

    return us.size() >= 2 && vs.size() >= 2;
}

bool PointInsideRegion(const std::vector<Point2d>& outer,
                       const std::vector<std::vector<Point2d>>& holes,
                       double u,
                       double v,
                       double eps)
{
    if (!PointInRing(outer, u, v, eps))
        return false;

    for (const std::vector<Point2d>& hole : holes)
    {
        if (PointInRing(hole, u, v, eps))
            return false;
    }

    return true;
}

double DistanceToPolylines(const std::vector<std::vector<Point2d>>& rings,
                           double u,
                           double v)
{
    double best = std::numeric_limits<double>::infinity();

    for (const std::vector<Point2d>& ring : rings)
    {
        if (ring.size() < 2)
            continue;

        for (std::size_t i = 0; i < ring.size(); ++i)
        {
            best = std::min(best,
                            DistanceToSegment(u, v, ring[i],
                                              ring[(i + 1) % ring.size()]));
        }
    }

    return best;
}
}  // namespace bpx::mesh::detail
