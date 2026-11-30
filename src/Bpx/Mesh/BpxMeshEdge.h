/**
 * @file BpxMeshEdge.h
 * @brief 网格边：两个节点下标的无向配对
 */
#ifndef BPX_MESH_EDGE_H_INCLUDED
#define BPX_MESH_EDGE_H_INCLUDED

#include <cstdint>

struct BpxMeshEdge
{
    std::uint32_t A = 0;
    std::uint32_t B = 0;
};

#endif  // BPX_MESH_EDGE_H_INCLUDED
