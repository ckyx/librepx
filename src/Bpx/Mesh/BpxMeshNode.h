/**
 * @file BpxMeshNode.h
 * @brief 网格节点：位置值的轻量包装，可直接当 BpxPoint3d 使用
 */
#ifndef BPX_MESH_NODE_H_INCLUDED
#define BPX_MESH_NODE_H_INCLUDED

#include "BpxPoint3d.h"

class BpxMeshNode
{
public:
    BpxMeshNode() = default;

    BpxMeshNode(double x, double y, double z)
        : m_Point(x, y, z)
    {
    }

    explicit BpxMeshNode(const BpxPoint3d& point)
        : m_Point(point)
    {
    }

    double X() const noexcept { return m_Point.X(); }
    double Y() const noexcept { return m_Point.Y(); }
    double Z() const noexcept { return m_Point.Z(); }

    const BpxPoint3d& Point() const noexcept { return m_Point; }

    /// 位置语义：与 BpxPoint3d 的调用点无缝互换（几何算法只认点）
    operator BpxPoint3d() const { return m_Point; }

private:
    BpxPoint3d m_Point{0.0, 0.0, 0.0};
};

#endif  // BPX_MESH_NODE_H_INCLUDED
