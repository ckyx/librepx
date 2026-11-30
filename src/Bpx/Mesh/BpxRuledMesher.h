/**
 * @file BpxRuledMesher.h
 * @brief 直纹面条带/列式网格生成类
 *
 * 从 BpxMeshFaceMesher.cpp 的文本包含片段迁入。算法状态由本类持有，
 * 对外只暴露两个普通 const 成员函数；拓扑修整和基础数学分别复用
 * BpxMeshTopologyOps 与 BpxMeshMath，不再重复实现。
 */
#ifndef BPX_RULED_MESHER_H_INCLUDED
#define BPX_RULED_MESHER_H_INCLUDED

#include "BpxMeshFaceMesher.h"
#include "BpxMeshFaceMesherInternal.h"
#include "BpxMeshMath.h"
#include "BpxMeshTopologyOps.h"

#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

class BpxSurface3d;
class BpxTpFace;

namespace bpx::mesh
{
class BpxRuledMesher
{
public:
    BpxRuledMesher() noexcept {}

    bool BuildRuledStrip(const BpxTpFace& face,
                         const BpxSurface3d& surface,
                         detail::RingData& outer,
                         detail::FaceData& data,
                         bool straightU,
                         double lengthEps) const;

    bool BuildRuledColumnMesh(const BpxTpFace& face,
                              const BpxSurface3d& surface,
                              const detail::RingData& outer,
                              const std::vector<detail::RingData>& holes,
                              detail::FaceData& data,
                              bool grainAlongU,
                              double lengthEps,
                              const BpxFaceMeshOptions& options,
                              BpxMeshStatus& status) const;

private:
    struct StripRow
    {
        double parameter = 0.0;
        std::uint32_t first = 0;
        std::uint32_t second = 0;
    };

    BpxMeshTopologyOps m_TopologyOps;
    BpxMeshMath m_Math;

    bool Fail(const char* reason) const;
    bool Fail(const char* reason, BpxMeshStatus& status) const;
    bool Rollback(detail::FaceData& data,
                  std::size_t nodeMark,
                  std::size_t triMark,
                  std::size_t uvMark,
                  BpxMeshStatus& status) const;

    bool FindNode(const std::vector<detail::Point2d>& native,
                  const detail::FaceData& data,
                  double u,
                  double v,
                  double lengthEps,
                  std::uint32_t& id) const;
    bool CollectStripRows(const std::vector<detail::Point2d>& native,
                          const detail::FaceData& data,
                          bool straightU,
                          double lengthEps,
                          const std::vector<double>& us,
                          const std::vector<double>& vs,
                          std::vector<StripRow>& rows) const;

    double StationOf(const detail::Point2d& point, bool grainAlongU) const;
    double GrainOf(const detail::Point2d& point, bool grainAlongU) const;
    std::pair<long long, long long> KeyOf(double u,
                                          double v,
                                          double weldTol) const;

    void AlignHoleParameters(
        const BpxSurface3d& surface,
        std::vector<std::vector<detail::Point2d>>& ringUv) const;
    void CastStation(const std::vector<detail::Point2d>& ring,
                     bool grainAlongU,
                     double station,
                     double stationTol,
                     double grainTol,
                     std::vector<double>& out,
                     bool& collinear) const;
};
}  // namespace bpx::mesh

#endif  // BPX_RULED_MESHER_H_INCLUDED
