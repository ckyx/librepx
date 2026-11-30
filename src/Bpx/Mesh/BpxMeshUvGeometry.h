/**
 * @file BpxMeshUvGeometry.h
 * @brief 参数域四边域几何：四角识别、四边切分、参数并集
 *
 * 通用二维谓词（点在环内、线段相交、共圆、共线）统一放在
 * `BpxMeshPredicates`，这里只保留参数域四边域专用的构造。
 *
 * 角点识别有两套启发式，别合并：`TrimmedBandCorners` 按归一化转角挑"最尖
 * 的四个拐点"，适用于弯曲带面（直纹面、环形带）；`BpxPatchGridMesher` 的
 * `FindPatchCorners` 按 ±u±v 四个对角方向取极值，适用于完整四边域。两者对
 * 同一条环会给出不同的角点，混用会直接改变网格。
 */
#ifndef BPX_MESH_UV_GEOMETRY_H_INCLUDED
#define BPX_MESH_UV_GEOMETRY_H_INCLUDED

#include "BpxMeshFaceMesherInternal.h"

#include <array>
#include <cstddef>
#include <vector>

namespace bpx::mesh
{
class BpxMeshUvGeometry
{
public:
    BpxMeshUvGeometry() noexcept {}

    bool TrimmedBandCorners(const std::vector<detail::Point2d>& ring,
                            double uWidth,
                            double vWidth,
                            std::array<std::size_t, 4>& corners) const;

    /// 按四个角点把环切成四条首尾都落在角点上的链（chain[c] 从 corners[c] 走到 corners[c+1]）
    void SliceRing(const std::vector<detail::Point2d>& ring,
                   const std::array<std::size_t, 4>& corners,
                   std::array<std::vector<detail::Point2d>, 4>& chains) const;

    std::vector<double> MergeTrimmedBandParams(
        const std::vector<double>& first,
        const std::vector<double>& second,
        double tol) const;

private:
    /// 归一化到 (uWidth, vWidth) 后的转角；角点识别的排序键
    double TrimmedBandTurn(const std::vector<detail::Point2d>& ring,
                           std::size_t index,
                           double uWidth,
                           double vWidth) const;
};
}  // namespace bpx::mesh

#endif  // BPX_MESH_UV_GEOMETRY_H_INCLUDED
