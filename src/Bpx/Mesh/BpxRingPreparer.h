/**
 * @file BpxRingPreparer.h
 * @brief 裁剪环采样、参数化与网格节点登记
 *
 * 从 BpxMeshFaceMesher.cpp 的匿名命名空间迁入；所有行为都是该类的普通
 * const 成员函数，不依赖文件级状态。
 */
#ifndef BPX_RING_PREPARER_H_INCLUDED
#define BPX_RING_PREPARER_H_INCLUDED

#include "BpxMeshFaceMesherInternal.h"

#include <cstdint>
#include <vector>

class BpxSurface3d;
class BpxTpWire;

namespace bpx::mesh
{
class BpxEdgeSampler;

class BpxRingPreparer
{
public:
    double SurfaceProjectionTolerance(const BpxSurface3d& surface,
                                      double linearDeflection,
                                      const detail::ParamWindow& window) const;

    bool AppendWireRing(const BpxTpWire& wire,
                        const BpxSurface3d& surface,
                        BpxEdgeSampler& sampler,
                        double periodU,
                        double periodV,
                        double projectionTolerance,
                        const detail::ParamWindow& window,
                        detail::RingData& ring,
                        BpxMeshStatus& status) const;

    void AppendRingsToMesh(detail::FaceData& data,
                           std::vector<detail::RingData>& rings) const;

private:
    bool ClosestParameter(const BpxSurface3d& surface,
                          const BpxPoint3d& point,
                          const detail::ParamWindow& window,
                          double& bestU,
                          double& bestV,
                          double& residual) const;
};
}  // namespace bpx::mesh

#endif  // BPX_RING_PREPARER_H_INCLUDED
