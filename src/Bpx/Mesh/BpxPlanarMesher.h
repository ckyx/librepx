/**
 * @file BpxPlanarMesher.h
 * @brief 平面片网格生成与内部点加密类
 *
 * 从 BpxMeshPlanar.inc 迁入。区域三角化、插点、孔部加密、投影网格与局部
 * 翻边都作为普通 const 成员函数；边键、向量运算和翻边优化复用已有类。
 */
#ifndef BPX_PLANAR_MESHER_H_INCLUDED
#define BPX_PLANAR_MESHER_H_INCLUDED

#include "BpxMeshDomain.h"
#include "BpxFaceMesher.h"
#include "BpxMesh.h"
#include "BpxMeshDomain.h"
#include "BpxTopologyOps.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>
#include "BpxNs.h"

namespace BpxNsGeometry { class BpxSurface3d; }
namespace BpxNsTopology { class BpxTpFace; }
namespace BpxNsMesh
{

class BpxLatticeQualityOps
{
public:
    BpxLatticeQualityOps() noexcept {}

    double TriangleMinAngleDeg(const BpxNsMeshDetail::Point2d& a,
                               const BpxNsMeshDetail::Point2d& b,
                               const BpxNsMeshDetail::Point2d& c) const;
    std::size_t DelaunayFlipLattice(
        std::vector<std::array<std::uint32_t, 3>>& tris,
        const std::vector<BpxNsMeshDetail::Point2d>& uvById,
        double areaEps,
        int maxPasses = 8) const;
    std::size_t ImproveLatticeAngles(
        std::vector<std::array<std::uint32_t, 3>>& tris,
        const std::vector<BpxNsMeshDetail::Point2d>& uvById,
        double areaEps,
        int maxPasses = 6) const;

private:
    struct FlipSeed
    {
        std::uint32_t U = 0;
        std::uint32_t V = 0;
        std::uint32_t A = 0;
        std::uint32_t B = 0;
        std::size_t T1 = 0;
        std::size_t T2 = 0;
    };

    BpxMeshMath m_Math;
    BpxMeshGeometry m_Geometry;
    BpxMeshTopoKeys m_Keys;
    // 只留二维谓词的调用，不再持有带面构造对象

    bool OrientedOpposite(const std::array<std::uint32_t, 3>& triangle,
                          std::uint32_t from,
                          std::uint32_t to,
                          std::uint32_t& opposite) const;
    std::vector<FlipSeed> CollectFlipSeeds(
        const std::vector<std::array<std::uint32_t, 3>>& tris) const;
};

class BpxPlanarMesher
{
public:
    BpxPlanarMesher() noexcept {}

    bool BuildPlanar(const BpxTpFace& face,
                     const BpxSurface3d& surface,
                     const BpxNsMeshDetail::RingData& outer,
                     const std::vector<BpxNsMeshDetail::RingData>& holes,
                     BpxNsMeshDetail::FaceData& data,
                     double linearDeflection,
                     BpxMeshStatus& status) const;

    bool BuildPlanarProjectedMesh(const BpxTpFace& face,
                                  const BpxSurface3d& surface,
                                  const std::vector<BpxNsMeshDetail::RingData>& rings,
                                  BpxNsMeshDetail::FaceData& data,
                                  double linearDeflection,
                                  BpxMeshStatus& status) const;

    /// 上一次 BuildPlanar 实际走的路径名（耳切 / 圆盘放射 / 圆环放射）
    const char* LastPath() const { return m_LastPath; }

private:
    BpxTopologyOps m_TopologyOps;
    BpxLatticeQualityOps m_LatticeQuality;
    BpxMeshMath m_Math;
    BpxMeshGeometry m_Geometry;
    BpxMeshTopoKeys m_Keys;

    double Cross2(const BpxNsMeshDetail::Point2d& a,
                  const BpxNsMeshDetail::Point2d& b,
                  const BpxNsMeshDetail::Point2d& c) const;

    double DistanceToEdge(const BpxNsMeshDetail::Point2d& p,
                          const BpxNsMeshDetail::Point2d& a,
                          const BpxNsMeshDetail::Point2d& b) const;

    bool InsertInteriorPoint(BpxNsMeshDetail::FaceData& data,
                             const BpxSurface3d& surface,
                             const BpxNsMeshDetail::Point2d& point,
                             double areaEps,
                             double lengthEps,
                             const BpxPoint3d* explicitPosition = nullptr) const;

    bool IsPlanarRefinePointAcceptable(
        const std::vector<BpxNsMeshDetail::Point2d>& outerUv,
        const std::vector<std::vector<BpxNsMeshDetail::Point2d>>& holeRings,
        const std::vector<std::vector<BpxNsMeshDetail::Point2d>>& allRings,
        double u,
        double v,
        double eps,
        double margin) const;

    bool PlanarRingIsStarShaped(const std::vector<BpxNsMeshDetail::Point2d>& ring,
                                BpxNsMeshDetail::Point2d& center,
                                double eps) const;

    /// 圆盘/圆环的标准放射三角化：环点足够贴合圆周时，圆盘从圆心向四周
    /// 扇形连，圆环按角度把内外环逐段对接。失败（环非圆、偏心跳动大、
    /// 落不出合法三角形）返回 false，调用方继续走耳切。
    bool BuildRadialPatch(const BpxSurface3d& surface,
                          const BpxNsMeshDetail::RingData& outer,
                          const std::vector<BpxNsMeshDetail::RingData>& holes,
                          BpxNsMeshDetail::FaceData& data,
                          const BpxVector3d& normal,
                          double lengthEps,
                          double areaEps) const;

    void RegisterPlaneUv(const std::vector<BpxNsMeshDetail::Point2d>& points,
                         BpxNsMeshDetail::FaceData& data) const;

    mutable const char* m_LastPath = "planar-earclip";
};

}  // namespace BpxNsMesh
#endif  // BPX_PLANAR_MESHER_H_INCLUDED
