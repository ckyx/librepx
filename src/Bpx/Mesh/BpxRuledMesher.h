/**
 * @file BpxRuledMesher.h
 * @brief 直纹面条带/列式网格生成类
 *
 * 从 BpxMeshFaceMesher.cpp 的文本包含片段迁入。算法状态由本类持有，
 * 对外只暴露两个普通 const 成员函数；拓扑修整和基础数学分别复用
 * BpxTopologyOps 与 BpxMeshMath，不再重复实现。
 */
#ifndef BPX_RULED_MESHER_H_INCLUDED
#define BPX_RULED_MESHER_H_INCLUDED

#include "BpxMeshDomain.h"
#include "BpxFaceMesher.h"
#include "BpxMesh.h"
#include "BpxMeshDomain.h"
#include "BpxTopologyOps.h"

#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>
#include "BpxNs.h"

namespace BpxNsGeometry { class BpxSurface3d; }
namespace BpxNsTopology { class BpxTpFace; }
namespace BpxNsMesh
{

class BpxRuledMesher
{
public:
    BpxRuledMesher() noexcept {}

    /// @param forceStrip 直方向强制只留一条带（曲率为 0 的方向网格数必须为 1）；
    ///        为 false 时允许按长宽比在直方向补行。
    bool BuildRuledStrip(const BpxTpFace& face,
                         const BpxSurface3d& surface,
                         BpxNsMeshDetail::RingData& outer,
                         BpxNsMeshDetail::FaceData& data,
                         bool straightU,
                         double lengthEps,
                         bool forceStrip = false) const;

private:
    struct StripRow
    {
        double parameter = 0.0;
        std::uint32_t first = 0;
        std::uint32_t second = 0;
    };

    BpxTopologyOps m_TopologyOps;
    BpxMeshMath m_Math;
    BpxUvGeometry m_UvGeometry;

    bool Fail(const char* reason) const;
    bool Fail(const char* reason, BpxMeshStatus& status) const;
    bool Rollback(BpxNsMeshDetail::FaceData& data,
                  std::size_t nodeMark,
                  std::size_t triMark,
                  std::size_t uvMark,
                  BpxMeshStatus& status) const;

    bool FindNode(const std::vector<BpxNsMeshDetail::Point2d>& native,
                  const BpxNsMeshDetail::FaceData& data,
                  double u,
                  double v,
                  double lengthEps,
                  std::uint32_t& id) const;
    bool CollectStripRows(const std::vector<BpxNsMeshDetail::Point2d>& native,
                          const BpxNsMeshDetail::FaceData& data,
                          bool straightU,
                          double lengthEps,
                          const std::vector<double>& us,
                          const std::vector<double>& vs,
                          std::vector<StripRow>& rows) const;
    /// 两弧链拉链：弧向采样对不上 1:1 时的带面建法。三角从一条弧顶点跨到另一
    /// 条弧的两个顶点，弧向取较细的那条链，直向仍只有一排单元。
    /// @param arcFirst/arcLast 两条弧在弧向参数上的位置
    bool BuildZipStrip(const BpxTpFace& face,
                       const BpxSurface3d& surface,
                       const std::vector<BpxNsMeshDetail::Point2d>& native,
                       BpxNsMeshDetail::FaceData& data,
                       bool straightU,
                       double lengthEps,
                       double arcFirst,
                       double arcLast,
                       BpxNsMeshDetail::RingData& outer) const;

    double StationOf(const BpxNsMeshDetail::Point2d& point, bool grainAlongU) const;
    double GrainOf(const BpxNsMeshDetail::Point2d& point, bool grainAlongU) const;
    std::pair<long long, long long> KeyOf(double u,
                                          double v,
                                          double weldTol) const;

    void AlignHoleParameters(
        const BpxSurface3d& surface,
        std::vector<std::vector<BpxNsMeshDetail::Point2d>>& ringUv) const;
    void CastStation(const std::vector<BpxNsMeshDetail::Point2d>& ring,
                     bool grainAlongU,
                     double station,
                     double stationTol,
                     double grainTol,
                     std::vector<double>& out,
                     bool& collinear) const;
};

}  // namespace BpxNsMesh
#endif  // BPX_RULED_MESHER_H_INCLUDED
