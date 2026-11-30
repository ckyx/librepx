#include "BpxMeshMath.h"

#include <algorithm>
#include <cmath>

namespace bpx::mesh
{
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

double BpxMeshGeometry::SignedArea2D(const detail::Point2d& a,
                                     const detail::Point2d& b,
                                     const detail::Point2d& c) const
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
}  // namespace bpx::mesh
