/**
 * @file BpxHoleMesher.h
 * @brief 孔的处理：底网格挖孔（BpxHolePunchMesher）与孔周收口（BpxHoleCollarStitcher）
 *
 * 挖孔：底网格铺满后按孔环挖空并收口。
 * 收口：两条闭环（阶梯环 ↔ 孔环）按转角/归一化周长同步推进，发一圈宽度均匀
 * 的放射状三角形，替代在窄长环带上必然退化的整块区域耳切。
 */
#ifndef BPX_HOLE_MESHER_H_INCLUDED
#define BPX_HOLE_MESHER_H_INCLUDED

#include "BpxFaceMesher.h"
#include "BpxMesh.h"
#include "BpxMeshDomain.h"
#include "BpxTopologyOps.h"
#include "BpxPoint2d.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>
#include "BpxNs.h"

namespace BpxNsGeometry { class BpxSurface3d; }
namespace BpxNsTopology { class BpxTpFace; }
namespace BpxNsMesh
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
     * @brief 两条环的点配对口径
     */
    enum class Mode
    {
        /// 按绕内环中心的转角配对：孔周环带（放射状收口）用它，
        /// 斜孔/贴边孔沿周长会漂移，只有转角是单调的。
        Angular,
        /// 按归一化周长配对：两条同向的"框"（外框 ↔ 内缩网格边界）用它，
        /// 宽扁的带面上转角会被压扁，周长才是沿边均匀的。
        Perimeter
    };

    /**
     * @brief 缝合两条闭环
     * @param outer 外环（阶梯环），顶点数可远多于内环
     * @param inner 内环（孔环）
     * @param triangles 输出三角形（节点 id 三元组），逆时针
     * @param mode 配对口径，默认转角（孔周收口）
     * @return 成功返回 true；拓扑或面积校验不通过返回 false
     */
    bool Stitch(const Loop& outer,
                const Loop& inner,
                std::vector<std::array<std::uint32_t, 3>>& triangles,
                Mode mode = Mode::Angular);

    /// 最近一次失败原因（调试用）
    const std::string& Error() const noexcept { return m_Error; }

private:
    /// 校验：每个三角形逆时针、面积不为零，且总面积等于环带面积
    bool Validate(const std::unordered_map<std::uint32_t, BpxPoint2d>& positions,
                  double expectedArea,
                  const std::vector<std::array<std::uint32_t, 3>>& triangles);

    std::string m_Error;
};

class BpxHolePunchMesher
{
public:
    BpxHolePunchMesher() noexcept {}

    bool PunchHolesIntoGridMesh(const BpxTpFace& face,
                                const BpxSurface3d& surface,
                                const BpxNsMeshDetail::RingData& outer,
                                const std::vector<BpxNsMeshDetail::RingData>& holes,
                                std::size_t triMark,
                                BpxNsMeshDetail::FaceData& data) const;

private:
    BpxTopologyOps m_TopologyOps;
    BpxMeshMath m_Math;
};

}  // namespace BpxNsMesh
#endif  // BPX_HOLE_MESHER_H_INCLUDED
