/**
 * @file BpxMeshNodeTable.h
 * @brief 身份优先的全局节点表：同位置（snap 内）节点复用同一个全局下标
 */
#ifndef BPX_MESH_NODETABLE_H_INCLUDED
#define BPX_MESH_NODETABLE_H_INCLUDED

#include "BpxPoint3d.h"

#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace bpx::mesh
{
class BpxMeshNodeTable final
{
public:
    /// 默认只吸收浮点噪声，不负责把"很近但不同"的特征并掉
    static constexpr double DefaultSnap = 1e-7;

    explicit BpxMeshNodeTable(double snap = DefaultSnap);

    /// 查找或插入；返回稳定的全局下标
    std::uint32_t InsertOrFind(const BpxPoint3d& point);

    std::size_t Size() const noexcept { return m_Points.size(); }

    const BpxPoint3d& Point(std::uint32_t index) const
    {
        return m_Points[index];
    }

    void Clear();

private:
    struct Cell
    {
        long long X = 0;
        long long Y = 0;
        long long Z = 0;

        bool operator==(const Cell& other) const noexcept
        {
            return X == other.X && Y == other.Y && Z == other.Z;
        }
    };

    struct CellHash
    {
        std::size_t operator()(const Cell& cell) const noexcept
        {
            std::size_t hash = 1469598103934665603ull;
            hash = (hash ^ static_cast<std::size_t>(cell.X)) *
                   1099511628211ull;
            hash = (hash ^ static_cast<std::size_t>(cell.Y)) *
                   1099511628211ull;
            hash = (hash ^ static_cast<std::size_t>(cell.Z)) *
                   1099511628211ull;
            return hash;
        }
    };

    Cell MakeCell(const BpxPoint3d& point) const noexcept;

private:
    double m_Snap;
    std::vector<BpxPoint3d> m_Points;
    std::unordered_map<Cell, std::vector<std::uint32_t>, CellHash> m_Buckets;
};
}  // namespace bpx::mesh

#endif  // BPX_MESH_NODETABLE_H_INCLUDED
