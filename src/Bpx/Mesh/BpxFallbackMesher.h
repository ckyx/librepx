/**
 * @file BpxFallbackMesher.h
 * @brief 名义参数域兜底网格生成类
 *
 * 从 BpxMeshFaceMesher.cpp 的文本包含片段迁入。参数窗口扩展、可展面条带、
 * 曲率栅格兜底都作为本类的普通 const 成员函数实现；曲面能力判定、几何度量、
 * 拓扑修整与绕序统一复用已有类。
 */
#ifndef BPX_FALLBACK_MESHER_H_INCLUDED
#define BPX_FALLBACK_MESHER_H_INCLUDED

#include "BpxMeshFaceMesher.h"
#include "BpxMeshFaceMesherInternal.h"
#include "BpxMeshMath.h"
#include "BpxMeshTopologyOps.h"
#include "BpxMeshTriangulationOps.h"
#include "BpxSurfaceTraitsAnalyzer.h"

#include <cstddef>
#include <cstdint>

class BpxSurface3d;
class BpxTpFace;

namespace bpx::mesh
{
class BpxFallbackMesher
{
public:
    BpxFallbackMesher() noexcept {}

    bool BuildParametricFallback(const BpxTpFace& face,
                                 double linearDeflection,
                                 double angularDeflection,
                                 std::size_t maxTriangles,
                                 detail::FaceData& data) const;

private:
    BpxMeshTopologyOps m_TopologyOps;
    BpxMeshTriangulationOps m_TriangulationOps;
    BpxMeshMath m_Math;
    BpxMeshGeometry m_Geometry;
    BpxSurfaceTraitsAnalyzer m_Traits;

    std::uint32_t AddNode(const BpxSurface3d& surface,
                          detail::FaceData& data,
                          double u,
                          double v) const;
    int Segments(int cells) const;
    void CurvatureCellCounts(const BpxSurface3d& surface,
                             double u0, double u1,
                             double v0, double v1,
                             double deflection,
                             int& cellsU, int& cellsV) const;
    bool BuildFullDevelopableStrip(const BpxTpFace& face,
                                   const BpxSurface3d& surface,
                                   detail::FaceData& data,
                                   double u0, double u1,
                                   double v0, double v1,
                                   double linearDeflection) const;
    void ExpandDomainFromWires(const BpxTpFace& face,
                               const BpxSurface3d& surface,
                               double& uMin, double& uMax,
                               double& vMin, double& vMax) const;
};
}  // namespace bpx::mesh

#endif  // BPX_FALLBACK_MESHER_H_INCLUDED
