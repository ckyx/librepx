/**
 * @file BpxBandGridMesher.h
 * @brief 带面结构网格生成类（参数域方格 + 边界裁剪）
 *
 * 算法主体是本类的普通 const 成员函数：按边界特征取行/列、按长宽比加密、
 * 逐格与裁剪环求交后出三角；拓扑修整、三角化检查、UV 几何和基础数学复用
 * 已有类。全部几何/网格类型的网格器里，只有本类负责"整面带被边界切开"的
 * 形态。
 */
#ifndef BPX_BAND_GRID_MESHER_H_INCLUDED
#define BPX_BAND_GRID_MESHER_H_INCLUDED

#include "BpxFaceMesher.h"
#include "BpxMesh.h"
#include "BpxMeshDomain.h"
#include "BpxTopologyOps.h"
#include "BpxTriangulationOps.h"
#include "BpxNs.h"

namespace BpxNsGeometry { class BpxSurface3d; }
namespace BpxNsTopology { class BpxTpFace; }
namespace BpxNsMesh
{

class BpxBandGridMesher
{
public:
    BpxBandGridMesher() noexcept {}

    bool BuildBandGrid(const BpxTpFace& face,
                       const BpxSurface3d& surface,
                       const BpxNsMeshDetail::RingData& outer,
                       BpxNsMeshDetail::FaceData& data,
                       const BpxMeshOptions& options,
                       BpxMeshStatus& status) const;

private:
    BpxTopologyOps m_TopologyOps;
    BpxTriangulationOps m_TriangulationOps;
    BpxMeshMath m_Math;
};

}  // namespace BpxNsMesh
#endif  // BPX_BAND_GRID_MESHER_H_INCLUDED
