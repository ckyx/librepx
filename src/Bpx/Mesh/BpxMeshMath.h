/**
 * @file BpxMeshMath.h
 * @brief Mesh 模块统一的基础数学与拓扑键工具类
 *
 * 这里刻意不使用 static 函数：所有工具都是无状态值对象上的 const 成员函数，
 * 便于在会话对象中注入、替换和测试；同时把此前散落在多个 TU 的边 key、
 * 点线距离、转角、三角角度等重复实现收敛到单一口径。
 */
#ifndef BPX_MESH_MATH_H_INCLUDED
#define BPX_MESH_MATH_H_INCLUDED

#include "BpxMeshTypes.h"
#include "BpxMeshTriangle.h"

#include <cstdint>

namespace bpx::mesh
{
/// 三维网格基础数学
class BpxMeshMath
{
public:
    BpxVector3d Difference(const BpxPoint3d& a, const BpxPoint3d& b) const;
    double Dot(const BpxVector3d& a, const BpxVector3d& b) const;
    BpxVector3d Cross(const BpxVector3d& a, const BpxVector3d& b) const;
    double Distance(const BpxPoint3d& a, const BpxPoint3d& b) const;
    double Distance2(const BpxPoint3d& a, const BpxPoint3d& b) const;
    bool IsFinite(const BpxPoint3d& p) const;
    BpxVector3d NormalizedOrZero(const BpxVector3d& normal) const;
};

/// 无向边 / 有向边 / 三角形的唯一键编码
class BpxMeshTopoKeys
{
public:
    std::uint64_t UndirectedEdge(std::uint32_t a, std::uint32_t b) const;
    std::uint64_t DirectedEdge(std::uint32_t a, std::uint32_t b) const;
    std::uint64_t Triangle(std::uint32_t a,
                           std::uint32_t b,
                           std::uint32_t c) const;
    std::uint64_t Triangle(const BpxMeshTriangle& triangle) const;
};

/// 几何度量：距离、转角、面积、角度
class BpxMeshGeometry
{
public:
    /// 与 detail::DistancePointToSegment 语义一致：返回**平方距离**
    double Distance2PointToSegment(const BpxPoint3d& point,
                                   const BpxPoint3d& a,
                                   const BpxPoint3d& b) const;

    /// 返回弧度制转角
    double TurnAngle(const BpxPoint3d& a,
                     const BpxPoint3d& b,
                     const BpxPoint3d& c) const;

    double Degrees(double radians) const;

    double TriangleMinAngleDegrees(double opposite,
                                   double left,
                                   double right) const;

    double SignedArea2D(const detail::Point2d& a,
                        const detail::Point2d& b,
                        const detail::Point2d& c) const;

    /// 弦中点相对两端连线的偏差（mm）
    double ChordDeviation(const BpxPoint3d& a,
                          const BpxPoint3d& b,
                          const BpxPoint3d& mid) const;
};
}  // namespace bpx::mesh

#endif  // BPX_MESH_MATH_H_INCLUDED
