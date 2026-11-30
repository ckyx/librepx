/**
 * @file BpxMeshBoundary.h
 * @brief 边界曲线采样、线框闭合与节点清理
 */
#ifndef BPX_MESH_BOUNDARY_H_INCLUDED
#define BPX_MESH_BOUNDARY_H_INCLUDED

#include "BpxIncrementalMesh.h"
#include "BpxMesh.h"
#include "BpxMeshSampling.h"
#include "BpxMeshTypes.h"

#include <cstdint>
#include <vector>

class BpxCurve3d;
class BpxTpCoEdge;
class BpxTpWire;

namespace bpx::mesh::detail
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
                bpx::mesh::BpxEdgeSampler& sampler,
                std::vector<BpxPoint3d>& boundary,
                BpxMeshStatus& status);
}  // namespace bpx::mesh::detail

#endif  // BPX_MESH_BOUNDARY_H_INCLUDED
