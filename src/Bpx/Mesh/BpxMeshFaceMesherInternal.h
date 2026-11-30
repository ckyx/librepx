/**
 * @file BpxMeshFaceMesherInternal.h
 * @brief 面网格流水线各算法类共享的内部状态类型
 *
 * 这些类型此前定义在 BpxMeshFaceMesher.cpp 的匿名命名空间里，导致相关算法
 * 只能以文本形式塞进 .inc。把它们集中到内部头文件后，算法可以迁到真正的
 * .h/.cpp 类中，而不必对外暴露。
 */
#ifndef BPX_MESH_FACE_MESHER_INTERNAL_H_INCLUDED
#define BPX_MESH_FACE_MESHER_INTERNAL_H_INCLUDED

#include "BpxMesh.h"
#include "BpxMeshTypes.h"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace bpx::mesh::detail
{
constexpr double kFaceMeshPointWeld = 1e-10;

/// 裁剪面三角化的数值口径
struct RefineTuning
{
    static constexpr double Aspect = 4.0;
    static constexpr double MinAspectRows = 12.0;
    static constexpr double EdgeSplitFactor = 1.6;
    static constexpr double StraightChordTolerance = 0.015;
    static constexpr double MaxEdgeParts = 64.0;
    static constexpr double SeedClearance = 0.35;
    static constexpr double MaxSeeds = 4096.0;
};

/// 一条裁剪环：位置、pcurve UV、曲面原生 UV
struct RingData
{
    std::vector<BpxPoint3d> Positions;
    std::vector<Point2d> UV;
    std::vector<Point2d> UVNative;
    bool NativeValid = true;
    bool UVValid = true;

    const std::vector<Point2d>& StructureUV() const
    {
        return NativeValid && UVNative.size() == UV.size() ? UVNative : UV;
    }
};

/// 曲面上的实际参数窗口（无界方向由边界反算）
struct ParamWindow
{
    double uMin = 0.0;
    double uMax = 1.0;
    double vMin = 0.0;
    double vMax = 1.0;
};

/// 参数域四边域网格：一条边界链（首尾都是角点）
struct UvChain
{
    std::vector<Point2d> points;

    const Point2d& Front() const { return points.front(); }
    const Point2d& Back() const { return points.back(); }
    std::size_t Size() const { return points.size(); }
    double DeltaU() const { return points.back().x - points.front().x; }
    double DeltaV() const { return points.back().y - points.front().y; }

    /// 链是否沿 U 方向（跨度以 U 为主）
    bool IsHorizontal() const
    {
        return std::abs(DeltaU()) >= std::abs(DeltaV());
    }
};

/// 单面网格构建的中间状态
struct FaceData
{
    BpxMesh Mesh;
    std::vector<Point2d> NodeUV;
};
}  // namespace bpx::mesh::detail

#endif  // BPX_MESH_FACE_MESHER_INTERNAL_H_INCLUDED
