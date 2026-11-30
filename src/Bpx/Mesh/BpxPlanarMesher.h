/**
 * @file BpxPlanarMesher.h
 * @brief 平面片网格生成与内部点加密类
 *
 * 从 BpxMeshPlanar.inc 迁入。区域三角化、插点、孔部加密、投影网格与局部
 * 翻边都作为普通 const 成员函数；边键、向量运算和翻边优化复用已有类。
 */
#ifndef BPX_PLANAR_MESHER_H_INCLUDED
#define BPX_PLANAR_MESHER_H_INCLUDED

#include "BpxLatticeQualityOps.h"
#include "BpxMeshFaceMesher.h"
#include "BpxMeshFaceMesherInternal.h"
#include "BpxMeshMath.h"
#include "BpxMeshTopologyOps.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

class BpxSurface3d;
class BpxTpFace;

namespace bpx::mesh
{
class BpxPlanarMesher
{
public:
    BpxPlanarMesher() noexcept {}

    bool BuildPlanar(const BpxTpFace& face,
                     const BpxSurface3d& surface,
                     const detail::RingData& outer,
                     const std::vector<detail::RingData>& holes,
                     detail::FaceData& data,
                     double linearDeflection,
                     BpxMeshStatus& status) const;

    void RefinePlanarHoles(detail::FaceData& data,
                           const BpxSurface3d& surface,
                           const detail::RingData& outer,
                           const std::vector<detail::RingData>& holes) const;

    bool BuildPlanarProjectedMesh(const BpxTpFace& face,
                                  const BpxSurface3d& surface,
                                  const std::vector<detail::RingData>& rings,
                                  detail::FaceData& data,
                                  double linearDeflection,
                                  BpxMeshStatus& status) const;

private:
    BpxMeshTopologyOps m_TopologyOps;
    BpxLatticeQualityOps m_LatticeQuality;
    BpxMeshMath m_Math;
    BpxMeshGeometry m_Geometry;
    BpxMeshTopoKeys m_Keys;

    double Cross2(const detail::Point2d& a,
                  const detail::Point2d& b,
                  const detail::Point2d& c) const;

    double DistanceToEdge(const detail::Point2d& p,
                          const detail::Point2d& a,
                          const detail::Point2d& b) const;

    bool InsertInteriorPoint(detail::FaceData& data,
                             const BpxSurface3d& surface,
                             const detail::Point2d& point,
                             double areaEps,
                             double lengthEps,
                             const BpxPoint3d* explicitPosition = nullptr) const;

    bool IsPlanarRefinePointAcceptable(
        const std::vector<detail::Point2d>& outerUv,
        const std::vector<std::vector<detail::Point2d>>& holeRings,
        const std::vector<std::vector<detail::Point2d>>& allRings,
        double u,
        double v,
        double eps,
        double margin) const;

    bool PlanarRingIsStarShaped(const std::vector<detail::Point2d>& ring,
                                detail::Point2d& center,
                                double eps) const;

    void RegisterPlaneUv(const std::vector<detail::Point2d>& points,
                         detail::FaceData& data) const;
};
}  // namespace bpx::mesh

#endif  // BPX_PLANAR_MESHER_H_INCLUDED
