/**
 * @file BpxMeshDomain.h
 * @brief 参数域环的几何工具：定向、矩形识别、点在材料区内
 */
#ifndef BPX_MESH_DOMAIN_H_INCLUDED
#define BPX_MESH_DOMAIN_H_INCLUDED

#include "BpxMeshTypes.h"

#include <vector>

namespace bpx::mesh::detail
{
/// 环的包围盒尺度（取两个方向跨度的较大者）
double RingScale(const std::vector<Point2d>& ring);

/**
 * @brief 识别"轴对齐矩形"外环
 * @param[out] us 去重后的 U 坐标（升序）
 * @param[out] vs 去重后的 V 坐标（升序）
 * @param eps 参数域容差
 * @return 外环所有点都落在包围盒四条边上且包围盒非退化时返回 true
 */
bool IsAxisAlignedRectangle(const std::vector<Point2d>& ring,
                            double eps,
                            std::vector<double>& us,
                            std::vector<double>& vs);

/// 点是否在材料区（外环内且不在任何孔内）；边界按 eps 计入
bool PointInsideRegion(const std::vector<Point2d>& outer,
                       const std::vector<std::vector<Point2d>>& holes,
                       double u,
                       double v,
                       double eps);

/// 点到一组二维折线的最短距离
double DistanceToPolylines(const std::vector<std::vector<Point2d>>& rings,
                           double u,
                           double v);
}  // namespace bpx::mesh::detail

#endif  // BPX_MESH_DOMAIN_H_INCLUDED
