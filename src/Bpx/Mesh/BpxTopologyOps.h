/**
 * @file BpxTopologyOps.h
 * @brief 网格拓扑修整与结构网格生成算法类
 *
 * 从 BpxMeshFaceMesher.cpp 的匿名命名空间迁入，所有能力都是该类的普通
 * const 成员函数，不依赖文件级 static/自由函数状态。
 */
#ifndef BPX_TOPOLOGY_OPS_H_INCLUDED
#define BPX_TOPOLOGY_OPS_H_INCLUDED

#include "BpxFaceMesher.h"
#include "BpxMesh.h"
#include "BpxMeshSampling.h"

#include <cstdint>
#include <vector>
#include "BpxNs.h"

namespace BpxNsGeometry { class BpxSurface3d; }
namespace BpxNsTopology { class BpxTpFace; }
namespace BpxNsGeometry { class BpxCurve3d; }
namespace BpxNsTopology { class BpxTpCoEdge; }
namespace BpxNsTopology { class BpxTpWire; }
namespace BpxNsMesh
{

class BpxEdgeSampler;

}  // namespace BpxNsMesh

namespace BpxNsMeshDetail
{
double DistancePointToSegment(const BpxPoint3d& p,
                              const BpxPoint3d& a,
                              const BpxPoint3d& b);
double ClampUnit(double x);
double TurnAngle(const BpxPoint3d& a,
                 const BpxPoint3d& b,
                 const BpxPoint3d& c);

bool Subdivide(const BpxCurve3d& curve,
               double t0,
               double t1,
               const BpxPoint3d& p0,
               const BpxPoint3d& p1,
               double linear,
               double angular,
               std::int32_t depth,
               std::vector<BpxPoint3d>& output);

bool SampleEdge(const BpxTpCoEdge& coEdge,
                double linearDeflection,
                double angularDeflection,
                std::vector<BpxPoint3d>& points);

/// 采样闭合线框并清理重复节点；失败时写入对应的 BpxMeshStatus
bool SampleWire(const BpxTpWire& wire,
                double linearDeflection,
                double angularDeflection,
                std::vector<BpxPoint3d>& boundary,
                BpxMeshStatus& status);

/**
 * @brief 由三角形统计网格边界边（只被一个三角形使用的无向边）
 * @param mesh 待统计的网格；结果整体替换 mesh.Boundary()
 * @note 节点下标越界的三角形按退化处理，不参与统计；
 *       结果按 (min,max) 键升序排列，保证同一网格重复调用结果稳定。
 */
void BuildBoundaryEdges(BpxMesh& mesh);

/**
 * @brief 用已有采样器会话采样闭合线框（复用其边缓存，保证接缝逐位一致）
 * @param sampler 会话级采样器；相邻面共享同一条边时直接命中缓存
 * @param[out] boundary 采样点列（首末点不重复）
 * @param[out] status 失败原因
 * @return 采样成功且点数 >= 3 时返回 true
 */
bool SampleWire(const BpxTpWire& wire,
                BpxNsMesh::BpxEdgeSampler& sampler,
                std::vector<BpxPoint3d>& boundary,
                BpxMeshStatus& status);
}  // namespace BpxNsMeshDetail

namespace BpxNsMesh
{

class BpxTopologyOps
{
public:
    bool IsDegenerate(const BpxMesh& mesh,
                      std::uint32_t a,
                      std::uint32_t b,
                      std::uint32_t c,
                      double* areaSquared = nullptr) const;

    void AppendTriangle(BpxMesh& mesh,
                        std::uint32_t a,
                        std::uint32_t b,
                        std::uint32_t c,
                        const BpxVector3d& reference) const;

    void DropDuplicateTriangles(BpxMesh& mesh) const;

    /// 把候选网格收敛到统一元件尺寸：按"过长边 / 过细长 / 弦高超差"三种
    /// 违约局部二分（只切内部边，裁剪环上的边一律不动，接缝因此天然一致）。
    /// 这是全局元件尺寸在单面内的落点——只靠弦高推密度，平面上永远只剩几个
    /// 跨越整张面的大三角。
    void RefineTriangles(const BpxSurface3d& surface,
                         BpxNsMeshDetail::FaceData& data,
                         double linearDeflection,
                         bool curved,
                         std::size_t maxTriangles = 0,
                         double targetEdge = 0.0) const;
    void CompactUnusedNodes(BpxNsMeshDetail::FaceData& data,
                            BpxNsMeshDetail::RingData* ring = nullptr) const;
    void FinalizeNormals(BpxMesh& mesh) const;
    void FillAnalyticNormals(const BpxSurface3d& surface,
                             const std::vector<BpxNsMeshDetail::Point2d>& uv,
                             BpxMesh& mesh) const;

    double BoundingWidth(const std::vector<BpxNsMeshDetail::Point2d>& ring,
                         double& widthU,
                         double& widthV) const;

    bool BuildStructuredGrid(const BpxTpFace& face,
                             const BpxSurface3d& surface,
                             const BpxNsMeshDetail::RingData& outer,
                             BpxNsMeshDetail::FaceData& data,
                             double eps,
                             const BpxMeshOptions& options) const;
};

}  // namespace BpxNsMesh
#endif  // BPX_TOPOLOGY_OPS_H_INCLUDED
