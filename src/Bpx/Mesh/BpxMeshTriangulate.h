/**
 * @file BpxMeshTriangulate.h
 * @brief 2D 耳切与带孔多边形三角化
 */
#ifndef BPX_MESH_TRIANGULATE_H_INCLUDED
#define BPX_MESH_TRIANGULATE_H_INCLUDED

#include "BpxMeshStatus.h"
#include "BpxMeshTypes.h"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace bpx::mesh::detail
{
bool EarClip(const std::vector<Point2d>& polygon,
             double areaEps,
             std::vector<std::uint32_t>& indices);

bool TriangulatePolygonWithHoles(
    const std::vector<Point2d>& outerInput,
    const std::vector<std::vector<Point2d>>& holeInputs,
    double eps,
    double areaEps,
    std::vector<std::uint32_t>& indices,
    std::vector<Point2d>* mergedOutput = nullptr);

/**
 * @brief 参数域区域三角化的统一入口（带孔多边形 → 三角索引）
 * @param outer 外环（顺序不作要求，内部按有向面积归一化）
 * @param holes 内环集合（孔洞），可为空
 * @param lengthEps 长度容差
 * @param areaEps 面积容差
 * @param[out] indices 三角索引，每三个连续元素一个三角形，
 *                     下标指向 mergedOutput（未提供时指向内部合并点表）
 * @param[out] mergedOutput 合并后的点表；桥接孔洞会插入重复端点，
 *                          因此其长度与原始输入点数不一定相同
 * @return 成功返回 BpxMeshStatus::Ok；退化输入或耳切失败返回具体失败原因
 */
BpxMeshStatus TriangulateRegion2d(
    const std::vector<Point2d>& outer,
    const std::vector<std::vector<Point2d>>& holes,
    double lengthEps,
    double areaEps,
    std::vector<std::uint32_t>& indices,
    std::vector<Point2d>* mergedOutput = nullptr);
}  // namespace bpx::mesh::detail

#endif  // BPX_MESH_TRIANGULATE_H_INCLUDED
