#include "BpxFaceMeshFinalizer.h"

#include "BpxMeshBoundary.h"
#include "BpxSurface3d.h"
#include "BpxTpFace.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace bpx::mesh
{
using detail::FaceData;
using detail::Point2d;
using detail::RingData;

BpxMeshAcceptance BpxFaceMeshFinalizer::Reaccept(
    const BpxSurface3d& surface,
    const BpxFaceMeshOptions& options,
    const std::vector<std::vector<BpxPoint3d>>& ringPoints,
    const FaceData& data) const
{
    return EvaluateFaceMeshAcceptance(data.Mesh, data.NodeUV, &surface,
                                      ringPoints, options.LinearDeflection,
                                      false);
}

void BpxFaceMeshFinalizer::ResetToRingNodes(
    const std::vector<RingData>& rings,
    FaceData& data) const
{
    std::size_t ringNodeCount = 0;

    for (const RingData& ring : rings)
        ringNodeCount += ring.Positions.size();

    data.Mesh.Nodes().resize(ringNodeCount);
    data.NodeUV.resize(ringNodeCount);
    data.Mesh.Triangles().clear();
}

BpxMesh BpxFaceMeshFinalizer::Finalize(
    const BpxTpFace& face,
    const BpxSurface3d& surface,
    const BpxFaceMeshOptions& options,
    const std::vector<RingData>& rings,
    FaceData& data,
    const char*& usedPath,
    BpxMeshStatus& status)
{
    // 与路径无关的采纳门禁：收尾翻边/光滑/收缩后再复验一次。
    std::vector<std::vector<BpxPoint3d>> ringPoints;
    ringPoints.reserve(rings.size());

    for (const RingData& ring : rings)
        ringPoints.push_back(ring.Positions);

    BpxMeshAcceptance acceptance = Reaccept(surface, options, ringPoints, data);

    if (!acceptance.IsValid)
    {
        ResetToRingNodes(rings, data);

        std::vector<RingData> holeRings(rings.begin() + 1, rings.end());

        bool repaired = m_FacetRefiner.RefineTrimmedFacets(
            surface, rings, face, data, 0, options, status);

        if (!repaired)
        {
            ResetToRingNodes(rings, data);

            repaired = m_TriangulationOps.TriangulateTrimmed(
                surface, face, rings.front(), holeRings, data,
                options.LinearDeflection, status);
        }

        acceptance = repaired ? Reaccept(surface, options, ringPoints, data)
                              : BpxMeshAcceptance();

        if (!acceptance.IsValid)
        {
            m_FallbackMesher.BuildParametricFallback(
                face, options.LinearDeflection, options.AngularDeflection,
                options.MaxTriangles, data);
            return data.Mesh;
        }

        usedPath = "validated-repair";
        m_TopologyOps.DropDuplicateTriangles(data.Mesh);
        m_TopologyOps.FillAnalyticNormals(surface, data.NodeUV, data.Mesh);
    }
    else
    {
        // 质量门禁：拓扑合法但满是细长条（minAng 1°~2°、长宽比 40+ 的
        // ruled/条带网格）的候选，着色会出现明暗条纹。用同样的验收/评分
        // 体系再试一次 Delaunay 插点细化，择优采纳；细化不成立或更差时
        // 保留原候选，绝不让结果变糟。
        const double currentScore =
            ScoreMeshAcceptance(acceptance, options.LinearDeflection);

        const bool poor =
            acceptance.MinAngleDeg < 6.0 || acceptance.MaxAspect > 12.0 ||
            (options.LinearDeflection > 0.0 &&
             acceptance.MaxChordDeviation > 1.5 * options.LinearDeflection);

        if (poor)
        {
            std::vector<BpxMeshNode> keptNodes = data.Mesh.Nodes();
            std::vector<BpxMeshTriangle> keptTriangles = data.Mesh.Triangles();
            std::vector<Point2d> keptUv = data.NodeUV;

            const auto Restore = [&]()
            {
                data.Mesh.Nodes() = std::move(keptNodes);
                data.Mesh.Triangles() = std::move(keptTriangles);
                data.NodeUV = std::move(keptUv);
            };

            ResetToRingNodes(rings, data);

            std::vector<RingData> holeRings(rings.begin() + 1, rings.end());

            bool alternative = m_FacetRefiner.RefineTrimmedFacets(
                surface, rings, face, data, 0, options, status);

            if (!alternative)
            {
                ResetToRingNodes(rings, data);

                alternative = m_TriangulationOps.TriangulateTrimmed(
                    surface, face, rings.front(), holeRings, data,
                    options.LinearDeflection, status);
            }

            if (!alternative)
            {
                Restore();
            }
            else
            {
                const BpxMeshAcceptance alternativeAcceptance =
                    Reaccept(surface, options, ringPoints, data);

                const double alternativeScore = ScoreMeshAcceptance(
                    alternativeAcceptance, options.LinearDeflection);

                if (!alternativeAcceptance.IsValid ||
                    alternativeScore <= currentScore)
                {
                    Restore();
                }
                else
                {
                    usedPath = "quality-repair";
                    m_TopologyOps.DropDuplicateTriangles(data.Mesh);
                }
            }
        }
    }

    // 路径无关的收尾法向：先按 NodeUV 统一补解析法向（gridclip/coons/
    // colgrid/annstitch/修复路径此前没有解析法向，几何叉积平均在曲面上
    // 会有面片感与明暗方向错；抛光移动过节点后旧法向也已过期，这里一并
    // 用最终 UV 重算），再由 FinalizeNormals 补零、归一化、方向校验。
    m_TopologyOps.FillAnalyticNormals(surface, data.NodeUV, data.Mesh);
    m_TopologyOps.FinalizeNormals(data.Mesh);
    detail::BuildBoundaryEdges(data.Mesh);
    data.Mesh.SetStatus(BpxMeshStatus::Ok);
    return data.Mesh;
}
}  // namespace bpx::mesh
