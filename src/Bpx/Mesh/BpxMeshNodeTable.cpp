#include "BpxMeshNodeTable.h"

#include <cmath>

namespace bpx::mesh
{
BpxMeshNodeTable::BpxMeshNodeTable(double snap)
    : m_Snap(snap > 0.0 && std::isfinite(snap) ? snap : DefaultSnap)
{
}

BpxMeshNodeTable::Cell BpxMeshNodeTable::MakeCell(
    const BpxPoint3d& point) const noexcept
{
    Cell cell;
    cell.X = static_cast<long long>(std::floor(point.X() / m_Snap));
    cell.Y = static_cast<long long>(std::floor(point.Y() / m_Snap));
    cell.Z = static_cast<long long>(std::floor(point.Z() / m_Snap));
    return cell;
}

std::uint32_t BpxMeshNodeTable::InsertOrFind(const BpxPoint3d& point)
{
    const Cell cell = MakeCell(point);

    std::uint32_t best = 0;
    double bestDistance = m_Snap;
    bool found = false;

    for (long long dx = -1; dx <= 1; ++dx)
    {
        for (long long dy = -1; dy <= 1; ++dy)
        {
            for (long long dz = -1; dz <= 1; ++dz)
            {
                const Cell neighbour{cell.X + dx, cell.Y + dy, cell.Z + dz};
                const auto bucket = m_Buckets.find(neighbour);

                if (bucket == m_Buckets.end())
                    continue;

                for (std::uint32_t index : bucket->second)
                {
                    const double distance = m_Points[index].Distance2(point);

                    if (distance <= bestDistance)
                    {
                        bestDistance = distance;
                        best = index;
                        found = true;
                    }
                }
            }
        }
    }

    if (found)
        return best;

    const std::uint32_t index =
        static_cast<std::uint32_t>(m_Points.size());

    m_Points.push_back(point);
    m_Buckets[cell].push_back(index);
    return index;
}

void BpxMeshNodeTable::Clear()
{
    m_Points.clear();
    m_Buckets.clear();
}
}  // namespace bpx::mesh
