#include "BpxMeshDomain.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>
#include "BpxNs.h"

namespace BpxNsMeshDetail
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
}  // namespace BpxNsMeshDetail

namespace BpxNsMesh
{

// ---- 基础数学与拓扑键（原 BpxMeshMath.cpp）----
namespace
{
constexpr double kPi = 3.141592653589793238462643383279502884;
}  // namespace

BpxVector3d BpxMeshMath::Difference(const BpxPoint3d& a,
                                    const BpxPoint3d& b) const
{
    return BpxVector3d(a.X() - b.X(), a.Y() - b.Y(), a.Z() - b.Z());
}

double BpxMeshMath::Dot(const BpxVector3d& a, const BpxVector3d& b) const
{
    return a.X() * b.X() + a.Y() * b.Y() + a.Z() * b.Z();
}

BpxVector3d BpxMeshMath::Cross(const BpxVector3d& a,
                               const BpxVector3d& b) const
{
    return BpxVector3d(a.Y() * b.Z() - a.Z() * b.Y(),
                       a.Z() * b.X() - a.X() * b.Z(),
                       a.X() * b.Y() - a.Y() * b.X());
}

double BpxMeshMath::Distance(const BpxPoint3d& a, const BpxPoint3d& b) const
{
    return std::sqrt(Distance2(a, b));
}

double BpxMeshMath::Distance2(const BpxPoint3d& a, const BpxPoint3d& b) const
{
    const double dx = a.X() - b.X();
    const double dy = a.Y() - b.Y();
    const double dz = a.Z() - b.Z();
    return dx * dx + dy * dy + dz * dz;
}

bool BpxMeshMath::IsFinite(const BpxPoint3d& p) const
{
    return std::isfinite(p.X()) && std::isfinite(p.Y()) && std::isfinite(p.Z());
}

BpxVector3d BpxMeshMath::NormalizedOrZero(const BpxVector3d& normal) const
{
    if (!std::isfinite(normal.X()) || !std::isfinite(normal.Y()) ||
        !std::isfinite(normal.Z()))
    {
        return BpxVector3d(0.0, 0.0, 0.0);
    }

    const double length = normal.Length();

    if (!(length > 1e-12))
        return BpxVector3d(0.0, 0.0, 0.0);

    return normal * (1.0 / length);
}

std::uint64_t BpxMeshTopoKeys::UndirectedEdge(std::uint32_t a,
                                              std::uint32_t b) const
{
    if (a > b)
        std::swap(a, b);

    return (static_cast<std::uint64_t>(a) << 32) |
           static_cast<std::uint64_t>(b);
}

std::uint64_t BpxMeshTopoKeys::DirectedEdge(std::uint32_t a,
                                            std::uint32_t b) const
{
    return (static_cast<std::uint64_t>(a) << 32) |
           static_cast<std::uint64_t>(b);
}

std::uint64_t BpxMeshTopoKeys::Triangle(std::uint32_t a,
                                        std::uint32_t b,
                                        std::uint32_t c) const
{
    std::uint32_t v[3] = {a, b, c};
    std::sort(v, v + 3);
    return (static_cast<std::uint64_t>(v[0]) << 42) |
           (static_cast<std::uint64_t>(v[1]) << 21) |
           static_cast<std::uint64_t>(v[2]);
}

std::uint64_t BpxMeshTopoKeys::Triangle(const BpxMeshTriangle& triangle) const
{
    return Triangle(triangle.A, triangle.B, triangle.C);
}

double BpxMeshGeometry::Distance2PointToSegment(const BpxPoint3d& point,
                                                const BpxPoint3d& a,
                                                const BpxPoint3d& b) const
{
    const BpxMeshMath math;
    const BpxVector3d ab = math.Difference(b, a);
    const BpxVector3d ap = math.Difference(point, a);
    const double denominator = math.Dot(ab, ab);

    if (!(denominator > 0.0))
        return point.Distance2(a);

    const double t = std::max(0.0, std::min(1.0, math.Dot(ap, ab) / denominator));
    const BpxPoint3d projection(a.X() + t * ab.X(),
                                a.Y() + t * ab.Y(),
                                a.Z() + t * ab.Z());

    return point.Distance2(projection);
}

double BpxMeshGeometry::TurnAngle(const BpxPoint3d& a,
                                  const BpxPoint3d& b,
                                  const BpxPoint3d& c) const
{
    const BpxMeshMath math;
    const BpxVector3d v0 = math.Difference(b, a);
    const BpxVector3d v1 = math.Difference(c, b);
    const double l0 = v0.Length();
    const double l1 = v1.Length();

    if (!(l0 > 0.0) || !(l1 > 0.0))
        return 0.0;

    const double cosine =
        std::max(-1.0, std::min(1.0, math.Dot(v0, v1) / (l0 * l1)));
    return std::acos(cosine);
}

double BpxMeshGeometry::Degrees(double radians) const
{
    return radians * 180.0 / kPi;
}

double BpxMeshGeometry::TriangleMinAngleDegrees(double opposite,
                                                double left,
                                                double right) const
{
    if (!(left > 0.0) || !(right > 0.0))
        return 0.0;

    double cosine = (left * left + right * right - opposite * opposite) /
                    (2.0 * left * right);
    cosine = std::max(-1.0, std::min(1.0, cosine));
    return Degrees(std::acos(cosine));
}

double BpxMeshGeometry::SignedArea2D(const BpxNsMeshDetail::Point2d& a,
                                     const BpxNsMeshDetail::Point2d& b,
                                     const BpxNsMeshDetail::Point2d& c) const
{
    return 0.5 * ((b.x - a.x) * (c.y - a.y) -
                  (c.x - a.x) * (b.y - a.y));
}

double BpxMeshGeometry::ChordDeviation(const BpxPoint3d& a,
                                       const BpxPoint3d& b,
                                       const BpxPoint3d& mid) const
{
    const double dx = 0.5 * (a.X() + b.X()) - mid.X();
    const double dy = 0.5 * (a.Y() + b.Y()) - mid.Y();
    const double dz = 0.5 * (a.Z() + b.Z()) - mid.Z();
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}
}  // namespace BpxNsMesh

