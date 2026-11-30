/**
 * @file BpxMeshTriangle.h
 * @brief 三角形：三个节点下标
 */
#ifndef BPX_MESH_TRIANGLE_H_INCLUDED
#define BPX_MESH_TRIANGLE_H_INCLUDED

#include <cstdint>

struct BpxMeshTriangle
{
    std::uint32_t A = 0;
    std::uint32_t B = 0;
    std::uint32_t C = 0;
};

#endif  // BPX_MESH_TRIANGLE_H_INCLUDED
