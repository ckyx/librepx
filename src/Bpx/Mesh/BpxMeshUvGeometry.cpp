#include "BpxMeshUvGeometry.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <vector>

namespace bpx::mesh
{
using detail::Point2d;

double BpxMeshUvGeometry::TrimmedBandTurn(
    const std::vector<Point2d>& ring,
    std::size_t index,
    double uWidth,
    double vWidth) const
{
    const std::size_t count = ring.size();
    const Point2d& prev = ring[(index + count - 1) % count];
    const Point2d& self = ring[index];
    const Point2d& next = ring[(index + 1) % count];

    const double ax = (self.x - prev.x) / uWidth;
    const double ay = (self.y - prev.y) / vWidth;
    const double bx = (next.x - self.x) / uWidth;
    const double by = (next.y - self.y) / vWidth;

    const double la = std::hypot(ax, ay);
    const double lb = std::hypot(bx, by);

    if (!(la > 1e-12) || !(lb > 1e-12))
        return 0.0;

    const double cosine = (ax * bx + ay * by) / (la * lb);
    return std::acos(std::max(-1.0, std::min(1.0, cosine)));
}

bool BpxMeshUvGeometry::TrimmedBandCorners(
    const std::vector<Point2d>& ring,
    double uWidth,
    double vWidth,
    std::array<std::size_t, 4>& corners) const
{
    const std::size_t count = ring.size();

    if (count < 12)
        return false;

    std::vector<double> turn(count);
    std::vector<std::size_t> order(count);

    for (std::size_t i = 0; i < count; ++i)
    {
        turn[i] = TrimmedBandTurn(ring, i, uWidth, vWidth);
        order[i] = i;
    }

    std::sort(order.begin(), order.end(),
              [&turn](std::size_t a, std::size_t b)
              { return turn[a] > turn[b]; });

    std::array<std::size_t, 4> chosen{0, 0, 0, 0};
    std::size_t found = 0;

    for (std::size_t k = 0; k < count && found < 4; ++k)
    {
        const std::size_t index = order[k];

        if (turn[index] < 0.52)
            break;

        if (turn[index] > 2.62)
            continue;

        bool adjacent = false;

        for (std::size_t c = 0; c < found; ++c)
        {
            const double du =
                std::fabs(ring[index].x - ring[chosen[c]].x) / uWidth;
            const double dv =
                std::fabs(ring[index].y - ring[chosen[c]].y) / vWidth;

            if (du * du + dv * dv < 0.05 * 0.05)
            {
                adjacent = true;
                break;
            }
        }

        if (!adjacent)
            chosen[found++] = index;
    }

    if (found != 4)
        return false;

    std::sort(chosen.begin(), chosen.end());
    corners = chosen;
    return true;
}

void BpxMeshUvGeometry::SliceRing(
    const std::vector<Point2d>& ring,
    const std::array<std::size_t, 4>& corners,
    std::array<std::vector<Point2d>, 4>& chains) const
{
    const std::size_t count = ring.size();

    for (std::size_t c = 0; c < 4; ++c)
    {
        chains[c].clear();

        std::size_t i = corners[c];
        const std::size_t stop = corners[(c + 1) % 4];

        while (true)
        {
            chains[c].push_back(ring[i]);

            if (i == stop)
                break;

            i = (i + 1) % count;
        }
    }
}

std::vector<double> BpxMeshUvGeometry::MergeTrimmedBandParams(
    const std::vector<double>& first,
    const std::vector<double>& second,
    double tol) const
{
    std::vector<double> merged;
    merged.reserve(first.size() + second.size());

    std::size_t i = 0;
    std::size_t j = 0;

    while (i < first.size() || j < second.size())
    {
        double value = 0.0;

        if (j >= second.size() ||
            (i < first.size() && first[i] <= second[j]))
            value = first[i++];
        else
            value = second[j++];

        if (!merged.empty() && value - merged.back() <= tol)
            continue;

        merged.push_back(value);
    }

    return merged;
}

}  // namespace bpx::mesh

