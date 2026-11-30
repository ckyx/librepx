/**
 * @file BpxMeshNormal.h
 * @brief 网格法向：向量值的轻量包装，可直接当 BpxVector3d 使用
 */
#ifndef BPX_MESH_NORMAL_H_INCLUDED
#define BPX_MESH_NORMAL_H_INCLUDED

#include "BpxVector3d.h"

class BpxMeshNormal
{
public:
    BpxMeshNormal() = default;

    BpxMeshNormal(double x, double y, double z)
        : m_Normal(x, y, z)
    {
    }

    explicit BpxMeshNormal(const BpxVector3d& normal)
        : m_Normal(normal)
    {
    }

    double X() const noexcept { return m_Normal.X(); }
    double Y() const noexcept { return m_Normal.Y(); }
    double Z() const noexcept { return m_Normal.Z(); }

    const BpxVector3d& Vector() const noexcept { return m_Normal; }

    operator BpxVector3d() const { return m_Normal; }

private:
    BpxVector3d m_Normal;
};

#endif  // BPX_MESH_NORMAL_H_INCLUDED
