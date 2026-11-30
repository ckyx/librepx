/**
 * @file BpxLatticeQualityOps.h
 * @brief 栅格三角网局部质量优化类
 *
 * 从 BpxMeshLattice.inc 抽出纯几何/拓扑优化部分。最小内角、Delaunay 翻边
 * 与最小角翻边都是普通 const 成员函数；边键、二维几何复用已有工具类。
 */
#ifndef BPX_LATTICE_QUALITY_OPS_H_INCLUDED
#define BPX_LATTICE_QUALITY_OPS_H_INCLUDED

#include "BpxMeshFaceMesherInternal.h"
#include "BpxMeshMath.h"
#include "BpxMeshPredicates.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace bpx::mesh
{
class BpxLatticeQualityOps
{
public:
    BpxLatticeQualityOps() noexcept {}

    double TriangleMinAngleDeg(const detail::Point2d& a,
                               const detail::Point2d& b,
                               const detail::Point2d& c) const;
    double MinimumTriangleAngle(const detail::FaceData& data,
                                const std::vector<detail::Point2d>& uvById,
                                std::size_t firstInterior) const;
    std::size_t DelaunayFlipLattice(
        std::vector<std::array<std::uint32_t, 3>>& tris,
        const std::vector<detail::Point2d>& uvById,
        double areaEps,
        int maxPasses = 8) const;
    std::size_t ImproveLatticeAngles(
        std::vector<std::array<std::uint32_t, 3>>& tris,
        const std::vector<detail::Point2d>& uvById,
        double areaEps,
        int maxPasses = 6) const;

private:
    struct FlipSeed
    {
        std::uint32_t U = 0;
        std::uint32_t V = 0;
        std::uint32_t A = 0;
        std::uint32_t B = 0;
        std::size_t T1 = 0;
        std::size_t T2 = 0;
    };

    BpxMeshMath m_Math;
    BpxMeshGeometry m_Geometry;
    BpxMeshTopoKeys m_Keys;
    // 只留二维谓词的调用，不再持有带面构造对象

    bool OrientedOpposite(const std::array<std::uint32_t, 3>& triangle,
                          std::uint32_t from,
                          std::uint32_t to,
                          std::uint32_t& opposite) const;
    std::vector<FlipSeed> CollectFlipSeeds(
        const std::vector<std::array<std::uint32_t, 3>>& tris) const;
};
}  // namespace bpx::mesh

#endif  // BPX_LATTICE_QUALITY_OPS_H_INCLUDED
