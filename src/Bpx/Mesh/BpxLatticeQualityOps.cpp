#include "BpxLatticeQualityOps.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace bpx::mesh
{
using detail::FaceData;
using detail::Point2d;

double BpxLatticeQualityOps::TriangleMinAngleDeg(const Point2d& a,
                                                 const Point2d& b,
                                                 const Point2d& c) const
{
    const auto Angle = [](const Point2d& o, const Point2d& p,
                          const Point2d& q)
    {
        const double ax = p.x - o.x;
        const double ay = p.y - o.y;
        const double bx = q.x - o.x;
        const double by = q.y - o.y;

        const double la = std::hypot(ax, ay);
        const double lb = std::hypot(bx, by);

        if (!(la > 0.0) || !(lb > 0.0))
            return 0.0;

        double cosine = (ax * bx + ay * by) / (la * lb);
        cosine = std::max(-1.0, std::min(1.0, cosine));

        return std::acos(cosine) * 180.0 / 3.14159265358979323846;
    };

    return std::min({Angle(a, b, c), Angle(b, c, a), Angle(c, a, b)});
}

double BpxLatticeQualityOps::MinimumTriangleAngle(
    const FaceData& data,
    const std::vector<Point2d>& uvById,
    std::size_t firstInterior) const
{
    double best = 180.0;

    for (const BpxMeshTriangle& triangle : data.Mesh.Triangles())
    {
        if (triangle.A < firstInterior || triangle.B < firstInterior ||
            triangle.C < firstInterior)
        {
            continue;
        }

        best = std::min(best, TriangleMinAngleDeg(uvById[triangle.A],
                                                  uvById[triangle.B],
                                                  uvById[triangle.C]));
    }

    return best;
}

bool BpxLatticeQualityOps::OrientedOpposite(
    const std::array<std::uint32_t, 3>& triangle,
    std::uint32_t from,
    std::uint32_t to,
    std::uint32_t& opposite) const
{
    for (int k = 0; k < 3; ++k)
    {
        if (triangle[k] == from && triangle[(k + 1) % 3] == to)
        {
            opposite = triangle[(k + 2) % 3];
            return true;
        }
    }

    return false;
}

std::vector<BpxLatticeQualityOps::FlipSeed>
BpxLatticeQualityOps::CollectFlipSeeds(
    const std::vector<std::array<std::uint32_t, 3>>& tris) const
{
    std::unordered_map<std::uint64_t, std::size_t> first;
    std::unordered_map<std::uint64_t, std::size_t> second;
    first.reserve(tris.size() * 3);
    second.reserve(tris.size());

    for (std::size_t t = 0; t < tris.size(); ++t)
    {
        for (int k = 0; k < 3; ++k)
        {
            const std::uint64_t key =
                m_Keys.UndirectedEdge(tris[t][k], tris[t][(k + 1) % 3]);

            if (!first.emplace(key, t).second)
                second.emplace(key, t);
        }
    }

    std::vector<FlipSeed> seeds;

    for (const auto& entry : first)
    {
        const auto other = second.find(entry.first);

        if (other == second.end())
            continue;

        const std::size_t t1 = entry.second;
        const std::size_t t2 = other->second;

        if (t1 >= tris.size() || t2 >= tris.size() || t1 == t2)
            continue;

        const std::uint32_t low =
            static_cast<std::uint32_t>(entry.first >> 32);
        const std::uint32_t high =
            static_cast<std::uint32_t>(entry.first & 0xffffffffu);

        FlipSeed seed;
        seed.T1 = t1;
        seed.T2 = t2;

        if (OrientedOpposite(tris[t1], low, high, seed.A))
        {
            seed.U = low;
            seed.V = high;
        }
        else if (OrientedOpposite(tris[t1], high, low, seed.A))
        {
            seed.U = high;
            seed.V = low;
        }
        else
        {
            continue;
        }

        if (!OrientedOpposite(tris[t2], seed.V, seed.U, seed.B) ||
            seed.A == seed.B)
        {
            continue;
        }

        seeds.push_back(seed);
    }

    return seeds;
}

std::size_t BpxLatticeQualityOps::DelaunayFlipLattice(
    std::vector<std::array<std::uint32_t, 3>>& tris,
    const std::vector<Point2d>& uvById,
    double areaEps,
    int maxPasses) const
{
    std::size_t flippedTotal = 0;

    for (int pass = 0; pass < maxPasses; ++pass)
    {
        const std::vector<FlipSeed> seeds = CollectFlipSeeds(tris);
        std::unordered_map<std::uint64_t, int> existing;
        existing.reserve(tris.size() * 3);

        for (const auto& triangle : tris)
        {
            for (int k = 0; k < 3; ++k)
            {
                ++existing[m_Keys.UndirectedEdge(
                    triangle[k], triangle[(k + 1) % 3])];
            }
        }

        std::vector<char> locked(tris.size(), 0);
        bool flipped = false;

        for (const FlipSeed& seed : seeds)
        {
            if (locked[seed.T1] != 0 || locked[seed.T2] != 0)
                continue;

            const Point2d& pu = uvById[seed.U];
            const Point2d& pv = uvById[seed.V];
            const Point2d& pa = uvById[seed.A];
            const Point2d& pb = uvById[seed.B];

            if (!(m_Geometry.SignedArea2D(pu, pb, pa) > 0.5 * areaEps) ||
                !(m_Geometry.SignedArea2D(pv, pa, pb) > 0.5 * areaEps))
            {
                continue;
            }

            if (!(detail::InCircle2d(pu, pv, pa, pb) > 0.0))
                continue;

            if (existing[m_Keys.UndirectedEdge(seed.A, seed.B)] != 0)
                continue;

            tris[seed.T1] = {seed.U, seed.B, seed.A};
            tris[seed.T2] = {seed.V, seed.A, seed.B};
            --existing[m_Keys.UndirectedEdge(seed.U, seed.V)];
            existing[m_Keys.UndirectedEdge(seed.A, seed.B)] = 2;
            locked[seed.T1] = 1;
            locked[seed.T2] = 1;
            flipped = true;
            ++flippedTotal;
        }

        if (!flipped)
            break;
    }

    return flippedTotal;
}

std::size_t BpxLatticeQualityOps::ImproveLatticeAngles(
    std::vector<std::array<std::uint32_t, 3>>& tris,
    const std::vector<Point2d>& uvById,
    double areaEps,
    int maxPasses) const
{
    std::size_t flippedTotal = 0;

    for (int pass = 0; pass < maxPasses; ++pass)
    {
        const std::vector<FlipSeed> seeds = CollectFlipSeeds(tris);
        std::unordered_map<std::uint64_t, int> existing;
        existing.reserve(tris.size() * 3);

        for (const auto& triangle : tris)
        {
            for (int k = 0; k < 3; ++k)
            {
                ++existing[m_Keys.UndirectedEdge(
                    triangle[k], triangle[(k + 1) % 3])];
            }
        }

        std::vector<char> locked(tris.size(), 0);
        bool flipped = false;

        for (const FlipSeed& seed : seeds)
        {
            if (locked[seed.T1] != 0 || locked[seed.T2] != 0)
                continue;

            const Point2d& pu = uvById[seed.U];
            const Point2d& pv = uvById[seed.V];
            const Point2d& pa = uvById[seed.A];
            const Point2d& pb = uvById[seed.B];

            if (!(m_Geometry.SignedArea2D(pu, pb, pa) > 0.5 * areaEps) ||
                !(m_Geometry.SignedArea2D(pv, pa, pb) > 0.5 * areaEps))
            {
                continue;
            }

            if (existing[m_Keys.UndirectedEdge(seed.A, seed.B)] != 0)
                continue;

            const double before = std::min(
                TriangleMinAngleDeg(pu, pv, pa),
                TriangleMinAngleDeg(pv, pu, pb));
            const double after = std::min(
                TriangleMinAngleDeg(pu, pb, pa),
                TriangleMinAngleDeg(pv, pa, pb));

            if (!(after > before + 0.25))
                continue;

            tris[seed.T1] = {seed.U, seed.B, seed.A};
            tris[seed.T2] = {seed.V, seed.A, seed.B};
            --existing[m_Keys.UndirectedEdge(seed.U, seed.V)];
            existing[m_Keys.UndirectedEdge(seed.A, seed.B)] = 2;
            locked[seed.T1] = 1;
            locked[seed.T2] = 1;
            flipped = true;
            ++flippedTotal;
        }

        if (!flipped)
            break;
    }

    return flippedTotal;
}
}  // namespace bpx::mesh
