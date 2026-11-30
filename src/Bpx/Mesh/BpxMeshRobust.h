/**
 * @file BpxMeshRobust.h
 * @brief 面网格的验收门禁、曲率驱动回退分辨率与确定性路径评分
 *
 * @details
 *   商业几何内核（Parasolid / ACIS）的网格器把「生成」和「验收」分开：
 *   每条生成路径只负责产出候选，公共的验收层统一检查索引、流形、覆盖、
 *   角度与弦高，评分层再决定采纳哪一条。本文件把这套职责从
 *   `BpxMeshFaceMesher.cpp` 里抽出来，供各条路径复用，避免每条路径各写
 *   一套判据、以及路径成功之后「一设 Ok 了之」的问题。
 */
#ifndef BPX_MESH_ROBUST_H_INCLUDED
#define BPX_MESH_ROBUST_H_INCLUDED

#include "BpxMesh.h"
#include "BpxMeshTypes.h"

#include <cstddef>
#include <cstdint>
#include <vector>

class BpxSurface3d;

namespace bpx::mesh
{
/// 面网格验收报告；拓扑类计数为 0 且 IsValid 为真才允许标 Ok
struct BpxMeshAcceptance
{
    bool IsValid = false;
    std::size_t TriangleCount = 0;
    std::size_t InvalidIndices = 0;
    std::size_t DegenerateTriangles = 0;
    std::size_t DuplicateTriangles = 0;
    std::size_t DirectedDuplicates = 0;
    std::size_t NonManifoldEdges = 0;
    /// 环节点没有被任何三角形引用（边界会留下缺口）
    std::size_t UnreferencedRingNodes = 0;
    /// 相邻环节点之间没有直接三角形边（T-junction / 被补点打断）
    std::size_t MissingRingEdges = 0;
    /// 网格边界端点不在任何环采样点上（边界另排了一套点，相邻面必现 T-junction）
    std::size_t OffRingBoundaryNodes = 0;
    double MinAngleDeg = 0.0;
    double MaxAspect = 0.0;
    double MinEdge = 0.0;
    /// 内部边中点相对曲面的最大弦高；边界边由共享采样负责，不计入
    double MaxChordDeviation = 0.0;
};

/**
 * @brief 对一张面网格做只读验收
 *
 * @param mesh         待验收网格
 * @param nodeUv       与节点对齐的原生参数坐标；少于节点数时跳过弦高检查
 * @param surface      曲面；为空时跳过弦高检查
 * @param ringPoints   每条环的采样点（外环在前）。按几何位置判定覆盖：
 *                     不同网格器有自己的节点表，编号不可比；一条几何直线上
 *                     被采样拆出的中间点不要求逐段出现在网格里
 * @param linearDeflection 线性偏差，用于弦高告警
 */
BpxMeshAcceptance EvaluateFaceMeshAcceptance(
    const BpxMesh& mesh,
    const std::vector<detail::Point2d>& nodeUv,
    const BpxSurface3d* surface,
    const std::vector<std::vector<BpxPoint3d>>& ringPoints,
    double linearDeflection,
    bool enforceRingEdges = true);

/**
 * @brief 曲率与转角驱动的回退栅格分辨率
 *
 * 不用 `1 / linearDeflection`：它的量纲是 1/mm，和零件尺寸无关。
 * 这里在三张参数截线上累加弧长与法向总转角，取 `R = Arc / Turn`，
 * 再由弦高 `h = sqrt(8 R d)` 与转角 `h = R theta` 的较小值反推格数。
 *
 * @return 夹在 [minCells, maxCells] 内，且格数平方不超过 maxTriangles/2
 *         （0 表示不限制）；输入/采样无效时返回 minCells
 */
int CurvatureGridResolution(const BpxSurface3d& surface,
                            double uMin, double uMax,
                            double vMin, double vMax,
                            double linearDeflection,
                            double angularDeflection,
                            int minCells,
                            int maxCells,
                            std::size_t maxTriangles);

/// 候选路径统一评分：拓扑不合格返回 -inf；越大越好
double ScoreMeshAcceptance(const BpxMeshAcceptance& acceptance,
                           double linearDeflection);
}  // namespace bpx::mesh

#endif  // BPX_MESH_ROBUST_H_INCLUDED
