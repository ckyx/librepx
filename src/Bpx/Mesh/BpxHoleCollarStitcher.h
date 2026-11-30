/**
 * @file  BpxHoleCollarStitcher.h
 * @brief 孔周收口的"两条闭环缝合"算法（放射状拉链，替代整块区域耳切）
 * @ingroup Mesh
 *
 * @details
 *   条带网格挖孔后，阶梯环（外）与孔环（内）之间是一条窄环带。原来把整块环带
 *   交给 2D 区域三角化（桥接 + 耳切），耳切在窄长环带上会退化成跨越大半个
 *   窗口的长扇形三角形，观感很差。
 *
 *   这里按两条环的归一化周长同步推进：每一步比较"外环走到下一个顶点"和"内环
 *   走到下一个顶点"的周长增量，推进增量小的那一条，发一个三角形。结果是一圈
 *   宽度均匀的放射状三角形，孔口呈扇形，环带其余部分保持长条，且只用两条环上
 *   已有的节点（不新增边界节点）。
 *
 *   只用 Math 层的纯 2D 算法（面积/朝向/周长参数），几何错误一律返回 false，
 *   由调用方回退。
 */
#ifndef BPX_MESH_HOLE_COLLAR_STITCHER_H_INCLUDED
#define BPX_MESH_HOLE_COLLAR_STITCHER_H_INCLUDED

#include "BpxPoint2d.h"

#include <array>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

namespace bpx::mesh
{
class BpxHoleCollarStitcher
{
public:
    /// 一条闭环：节点 id + 该节点在度量平面上的坐标
    struct Loop
    {
        std::vector<BpxPoint2d> Positions;
        std::vector<std::uint32_t> NodeIds;

        std::size_t Size() const noexcept { return NodeIds.size(); }
    };

    /**
     * @brief 缝合两条闭环
     * @param outer 外环（阶梯环），顶点数可远多于内环
     * @param inner 内环（孔环）
     * @param triangles 输出三角形（节点 id 三元组），逆时针
     * @return 成功返回 true；拓扑或面积校验不通过返回 false
     */
    bool Stitch(const Loop& outer,
                const Loop& inner,
                std::vector<std::array<std::uint32_t, 3>>& triangles);

    /// 最近一次失败原因（调试用）
    const std::string& Error() const noexcept { return m_Error; }

private:
    /// 校验：每个三角形逆时针、面积不为零，且总面积等于环带面积
    bool Validate(const std::unordered_map<std::uint32_t, BpxPoint2d>& positions,
                  double expectedArea,
                  const std::vector<std::array<std::uint32_t, 3>>& triangles);

    std::string m_Error;
};
}  // namespace bpx::mesh

#endif  // BPX_MESH_HOLE_COLLAR_STITCHER_H_INCLUDED
