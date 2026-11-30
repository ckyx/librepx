/**
 * @file BpxMeshTypes.h
 * @brief Mesh 内部的小型纯数据类型与向量辅助
 */
#ifndef BPX_MESH_TYPES_H_INCLUDED
#define BPX_MESH_TYPES_H_INCLUDED

#include "BpxPoint3d.h"
#include "BpxVector3d.h"

#include <cmath>
#include <cstdint>

namespace bpx::mesh::detail
{
/// 参数平面上的二维点，source 指回原始边界节点
struct Point2d
{
    double x = 0.0;
    double y = 0.0;
    std::uint32_t source = 0;
};

struct PlaneFrame
{
    BpxPoint3d origin;
    BpxVector3d u;
    BpxVector3d v;
    BpxVector3d n;
};

inline BpxVector3d Difference(const BpxPoint3d& a, const BpxPoint3d& b)
{
    return BpxVector3d(a.X() - b.X(), a.Y() - b.Y(), a.Z() - b.Z());
}

inline double Dot(const BpxVector3d& a, const BpxVector3d& b)
{
    return a.X() * b.X() + a.Y() * b.Y() + a.Z() * b.Z();
}

inline BpxVector3d Cross(const BpxVector3d& a, const BpxVector3d& b)
{
    return BpxVector3d(a.Y() * b.Z() - a.Z() * b.Y(),
                       a.Z() * b.X() - a.X() * b.Z(),
                       a.X() * b.Y() - a.Y() * b.X());
}

/// 两点间距离（与 BpxPoint3d::Distance2 不同，返回**非平方**距离）
inline double PointDistance(const BpxPoint3d& a, const BpxPoint3d& b)
{
    return std::sqrt(Dot(Difference(a, b), Difference(a, b)));
}

/// 点坐标是否全部为有限值
inline bool IsFinitePoint(const BpxPoint3d& point)
{
    return std::isfinite(point.X()) &&
           std::isfinite(point.Y()) &&
           std::isfinite(point.Z());
}
}  // namespace bpx::mesh::detail

#endif  // BPX_MESH_TYPES_H_INCLUDED
