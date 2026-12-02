/**
 * @file BpxFaceMeshBuilder.cpp
 * @brief 单面网格主入口：环采样 → 工厂派发 → 边界修复 / 内部优化 → 收尾
 *
 * 本文件只做流水线编排与后处理；具体分类三角化在各自的网格器类里，
 * 拓扑与度量工具在 BpxTopologyOps / BpxMeshGeometry 里。
 */

#include "BpxFaceMeshBuilder.h"

#include "BpxIncrementalMesh.h"

#include "BpxMesherFactory.h"
#include "BpxTopologyOps.h"
#include "BpxMeshDomain.h"
#include "BpxMesh.h"
#include "BpxMeshRobust.h"
#include "BpxMeshSampling.h"
#include "BpxTriangulationOps.h"
#include "BpxSurface3d.h"
#include "BpxTpCoEdge.h"
#include "BpxTpEdge.h"
#include "BpxTpFace.h"
#include "BpxTpWire.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>
#include "BpxNs.h"

namespace BpxNsMesh
{

using BpxNsMeshDetail::FaceData;
using BpxNsMeshDetail::ParamWindow;
using BpxNsMeshDetail::Point2d;
using BpxNsMeshDetail::RingData;

constexpr std::uint32_t kInvalidNode = 0xFFFFFFFFu;

BpxMesh BpxFaceMeshBuilder::BuildFaceMesh(const BpxTpFace& face,
                                          const BpxMeshOptions& requestedOptions,
                                          BpxEdgeSampler& sampler,
                                          BpxMeshTiming* timing) const
{
    FaceData data;

    // 六段计时：每段只累加自己的增量，Total 记"从入口到本段结束"的累计，
    // 这样中间增删阶段也不会把前一段的时间算进来。timing 为空时细节只喂给
    // trace，不对外暴露。
    BpxMeshTiming localTiming;
    BpxMeshTiming& clock = timing != nullptr ? *timing : localTiming;

    const auto tStart = std::chrono::steady_clock::now();
    double marked = 0.0;
    const auto Elapsed = [&](double& slot, const char* tag)
    {
        const double seconds = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - tStart).count();
        slot += seconds - marked;
        marked = seconds;
        clock.Total = seconds;

        if (std::getenv("BPX_MESH_TIME") == nullptr)
            return;

        std::fprintf(stderr, "[time] id=%d %-12s %.3fs\n", face.Id(), tag, seconds);
    };

    // 本面可调的一份副本：边界实际站距可能比"整件目标边长"细得多，面内格距
    // 必须跟着边界走（环建完之后 clamp，见 AppendRingsToMesh 之后）。
    BpxMeshOptions options = requestedOptions;

    const BpxSurface3d& surface = face.Surface();

    // 裁剪环上的长直边先按整件格距分段：这些边如果只有两个端点，孔/缝两侧
    // 的点相距上百毫米，内部撒点再多，Delaunay 也只能在它们之间连出细长条
    // （实测窄缝两侧就是一排黑纹）。分段表由壳网格给出（只有"两侧面都不是
    // 平面"的边在里面），单面入口不填，行为不变。
    if (options.EdgeRefineSet != nullptr && options.EdgeSegmentLength > 0.0)
    {
        const auto refineWire = [&](const BpxTpWire& wire)
        {
            for (std::size_t i = 0; i < wire.CoEdgeCount(); ++i)
            {
                const BpxTpEdge& edge = wire.GetCoEdge(i).GetEdge();

                if (options.EdgeRefineSet->count(&edge) != 0)
                    sampler.RefineToMaxSegment(edge, options.EdgeSegmentLength);
            }
        };

        refineWire(face.OuterWire());

        for (std::size_t i = 0; i < face.InnerWireCount(); ++i)
            refineWire(face.GetInnerWire(i));
    }

    double uMin = 0.0;
    double uMax = 1.0;
    double vMin = 0.0;
    double vMax = 1.0;
    surface.ParameterDomain(uMin, uMax, vMin, vMax);

    const double periodU =
        std::isfinite(uMax - uMin) && uMax > uMin ? uMax - uMin : 0.0;
    const double periodV =
        std::isfinite(vMax - vMin) && vMax > vMin ? vMax - vMin : 0.0;

    // 名义参数域对无界方向（圆柱 v）不可信：先用边采样点的原生反算结果
    // 求出这张面真实的参数窗口，最近的参数点搜索与容差采样都在这上面做。
    ParamWindow window{uMin, uMax, vMin, vMax};
    const ParamWindow native = ComputeNativeWindow(face, surface, sampler, window);

    if (std::isfinite(native.uMin) && std::isfinite(native.uMax) &&
        std::isfinite(native.vMin) && std::isfinite(native.vMax) &&
        native.uMax > native.uMin && native.vMax > native.vMin)
    {
        window = native;
    }

    const double projectionTolerance =
        m_RingPreparer.SurfaceProjectionTolerance(surface, options.LinearDeflection, window);

    BpxMeshStatus status = BpxMeshStatus::Ok;

    std::vector<RingData> rings;
    rings.reserve(1 + face.InnerWireCount());

    RingData outer;

    if (!m_RingPreparer.AppendWireRing(face.OuterWire(), surface, sampler,
                        periodU, periodV, projectionTolerance,
                        window, outer, status))
    {
        if (std::getenv("BPX_MESH_TRACE") != nullptr)
            std::fprintf(stderr, "[face] id=%d outer-ring-failed (%s)\n",
                         face.Id(), BpxMeshStatusName(status));

        // 外环失败必须给出明确状态：空网格 + Empty 会让调用方误以为
        // "这张面本来就没有几何"，而不是"线框/投影有问题"。
        data.Mesh.SetStatus(status);
        return data.Mesh;
    }

    rings.push_back(outer);

    for (std::size_t i = 0; i < face.InnerWireCount(); ++i)
    {
        RingData hole;

        if (!m_RingPreparer.AppendWireRing(face.GetInnerWire(i), surface, sampler,
                            periodU, periodV, projectionTolerance,
                            window, hole, status))
        {
            data.Mesh.SetStatus(status);
            return data.Mesh;
        }

        rings.push_back(hole);
    }

    // 直边收口已经在 BpxEdgeSampler 里按"每条 B-Rep 边"完成；这里不能再
    // 对整条裁剪环做共线合并——采样器为了共享边一致性保留下来的行界点
    // （两条直边/一条直边与一张曲面的交点）在环级看来也是共线的，合并掉
    // 会让相邻面拿到不同的边界折线，表现为圆锥/NURBS 交线处的 T 形错位。
    m_RingPreparer.AppendRingsToMesh(data, rings);

    Elapsed(clock.Ring, "ring");

    // 边界站点是这张面**已经存在**的站点：面内格距如果比它粗，格线就永远
    // 穿不过边界点，缝合列（母线、孔周）只能靠拉链硬接，出来一堆大小不一的
    // 三角。这里只给格网一个站点间距上限（GridStationLength），不动整件的
    // 目标边长——细化/撒点仍按整件口径，免得一张面被边界带得过密。
    {
        std::vector<double> steps;

        for (const RingData& ring : rings)
        {
            const std::vector<BpxPoint3d>& points = ring.Positions;

            for (std::size_t i = 0; i + 1 < points.size(); ++i)
            {
                const double dx = points[i + 1].X() - points[i].X();
                const double dy = points[i + 1].Y() - points[i].Y();
                const double dz = points[i + 1].Z() - points[i].Z();
                const double length = std::sqrt(dx * dx + dy * dy + dz * dz);

                if (length > 0.0)
                    steps.push_back(length);
            }
        }

        if (!steps.empty())
        {
            const std::size_t mid = steps.size() / 2;
            std::nth_element(steps.begin(), steps.begin() + mid, steps.end());
            options.GridStationLength = steps[mid];

            if (std::getenv("BPX_MESH_TRACE") != nullptr)
                std::fprintf(stderr, "[face] id=%d station=%.4f target=%.4f\n",
                             face.Id(), options.GridStationLength,
                             options.TargetEdgeLength);
        }
    }

    if (std::getenv("BPX_MESH_TRACE") != nullptr)
    {
        for (std::size_t r = 0; r < rings.size(); ++r)
        {
            const std::vector<Point2d>& uv = BpxNsMeshDetail::StructureUvOf(rings[r]);
            double u0 = uv.front().x, u1 = u0, v0 = uv.front().y, v1 = v0;

            for (const Point2d& point : uv)
            {
                u0 = std::min(u0, point.x);
                u1 = std::max(u1, point.x);
                v0 = std::min(v0, point.y);
                v1 = std::max(v1, point.y);
            }

            double area = 0.0;

            for (std::size_t i = 0; i < uv.size(); ++i)
            {
                const Point2d& a = uv[i];
                const Point2d& b = uv[(i + 1) % uv.size()];
                area += a.x * b.y - b.x * a.y;
            }

            area *= 0.5;

            std::fprintf(stderr,
                         "[face] id=%d ring%zu pts=%zu u=[%.3f,%.3f] v=[%.3f,%.3f] area=%.5f\n",
                         face.Id(), r, uv.size(), u0, u1, v0, v1, area);

            if (std::getenv("BPX_MESH_TRACE_UV") != nullptr)
            {
                for (std::size_t i = 0; i < uv.size(); ++i)
                {
                    const Point2d& point = uv[i];
                    const BpxPoint3d& p = rings[r].Positions[i];

                    std::fprintf(stderr, "  uv %.4f %.4f  xyz %.4f %.4f %.4f\n",
                                 point.x, point.y, p.X(), p.Y(), p.Z());
                }
            }
        }
    }

    // 面级能力描述子：只在这里采样一次，后面所有分支共享同一份结论。
    SurfaceTraits traits;

    {
        const std::vector<Point2d>& nativeUv = BpxNsMeshDetail::StructureUvOf(rings.front());

        double tU0 = nativeUv.front().x;
        double tU1 = tU0;
        double tV0 = nativeUv.front().y;
        double tV1 = tV0;

        for (const Point2d& point : nativeUv)
        {
            tU0 = std::min(tU0, point.x);
            tU1 = std::max(tU1, point.x);
            tV0 = std::min(tV0, point.y);
            tV1 = std::max(tV1, point.y);
        }

        double modelScale = 1.0;

        for (const BpxMeshNode& node : data.Mesh.Nodes())
        {
            modelScale = std::max(
                modelScale,
                std::max(std::abs(node.X()),
                         std::max(std::abs(node.Y()),
                                  std::abs(node.Z()))));
        }

        traits = m_SurfaceTraits.Analyze(surface, tU0, tU1, tV0, tV1, modelScale);
    }

    // 派发：按 STEP 曲面类型 + 内环数量构造唯一一个分类网格器（工厂模式）。
    // 面型决定方法，不再让一堆候选并排打分——同一类面在任何模型上都走同一套算法。
    double widthU = 0.0;
    double widthV = 0.0;
    const double domainScale =
        m_TopologyOps.BoundingWidth(BpxNsMeshDetail::StructureUvOf(rings.front()), widthU, widthV);
    const double domainEps =
        std::max(1e-9, 1e-6 * std::max(domainScale, 1.0));

    const FaceSurfaceKind kind = BpxMesherFactory::Classify(surface, traits);

    if (std::getenv("BPX_MESH_TRACE") != nullptr)
        std::fprintf(stderr,
                     "[factory] id=%d kind=%s holes=%zu straight=%d/%d\n",
                     face.Id(), FaceSurfaceKindName(kind),
                     rings.size() - 1,
                     traits.straightU ? 1 : 0, traits.straightV ? 1 : 0);

    FaceMesherTools tools{m_TopologyOps, m_PlanarMesher, m_RuledMesher,
                          m_BandGridMesher, m_HolePunchMesher, m_FacetRefiner};

    bool built = false;
    bool structural = false;
    const char* usedPath = "fallback";

    if (!rings.front().UVValid)
    {
        if (std::getenv("BPX_MESH_TRACE") != nullptr)
            std::fprintf(stderr, "[face] id=%d boundary-uv-invalid\n", face.Id());
    }
    else
    {
        // 每次尝试都从环节点基线出发：分类网格器可能追加/重建节点表，失败
        // 必须整体回滚，否则 Delaunay 会拿到别人的半张网当基线。
        const auto baseNodes = data.Mesh.Nodes();
        const auto baseTriangles = data.Mesh.Triangles();
        const auto baseUvs = data.NodeUV;
        const auto baseNormals = data.Mesh.Normals();

        const auto Rollback = [&]()
        {
            data.Mesh.Nodes() = baseNodes;
            data.Mesh.Triangles() = baseTriangles;
            data.NodeUV = baseUvs;
            data.Mesh.Normals() = baseNormals;
        };

        FaceMeshRequest request{face, surface, rings, data, options, traits,
                                status, domainEps};

        std::unique_ptr<BpxFaceMesher> mesher =
            BpxMesherFactory::Create(kind, rings.size() - 1, tools);

        if (mesher)
        {
            built = mesher->Build(request);

            if (built)
            {
                usedPath = mesher->Name();
                structural = mesher->Structural();
            }
            else
            {
                Rollback();
            }
        }

        // 边界点不在这张平面上：面本身有问题，继续兜底只会掩盖坏面
        if (!built && kind == FaceSurfaceKind::Plane &&
            status == BpxMeshStatus::PlaneDeviation)
        {
            if (std::getenv("BPX_MESH_TRACE") != nullptr)
                std::fprintf(stderr, "[face] id=%d path=plane-deviation\n", face.Id());

            data.Mesh.SetStatus(status);
            return data.Mesh;
        }

        // 分类未命中，或该类自己失败：Delaunay 是唯一退路
        if (!built)
        {
            std::unique_ptr<BpxFaceMesher> fallback =
                BpxMesherFactory::CreateDelaunayFallback(tools);

            if (fallback != nullptr && fallback->Build(request))
            {
                built = true;
                usedPath = fallback->Name();
                structural = fallback->Structural();
            }
            else
            {
                Rollback();
            }
        }
    }

    Elapsed(clock.Factory, "factory");

    if (!built)
    {
        // 裁剪失败或参数域退化：退回整张名义 patch，并明确标记为近似
        m_FallbackMesher.BuildParametricFallback(face, options.LinearDeflection,
                                options.AngularDeflection,
                                options.MaxTriangles, data);

        if (std::getenv("BPX_MESH_TRACE") != nullptr)
            std::fprintf(stderr, "[face] id=%d path=param-fallback tris=%zu nodes=%zu\n",
                         face.Id(), data.Mesh.Triangles().size(),
                         data.Mesh.Nodes().size());

        return data.Mesh;
    }

    // 平面族只做耳切收尾：与旧平面分支一致——边界就是环站点，不补环、不抛光
    if (kind == FaceSurfaceKind::Plane)
    {
        m_Post.FinishPathMesh(surface, data, options, traits.developable);

        if (std::getenv("BPX_MESH_TRACE") != nullptr)
            std::fprintf(stderr, "[face] id=%d path=%s tris=%zu nodes=%zu\n",
                         face.Id(), usedPath, data.Mesh.Triangles().size(),
                         data.Mesh.Nodes().size());

        return data.Mesh;
    }

    // 环节点必须落在网格边界上：先补点，补不上就整体重网格，再不行走参数化兜底。
    if (!m_Post.RepairRingBoundary(face, surface, rings, data, options, status, usedPath))
        return data.Mesh;

    Elapsed(clock.Repair, "repair");
    m_TopologyOps.DropDuplicateTriangles(data.Mesh);

    // 局部质量优化：内部顶点做 Laplacian 光滑并投影回曲面，内部边做"最大化
    // 最小角"的翻边。裁剪环上的节点一律不动，所以拓扑、接缝、孔洞都不变。
    // 结构网格不抛光：行列/条带靠参数对齐取得平整，位移内部点只会把条带的
    // 弦高弄坏（实测某圆锥带面 0.245 → 1.366，超容差 13 倍）。
    if (!structural)
        m_Post.RefineFaceInterior(surface, rings, data, options);

    Elapsed(clock.Smooth, "smooth");

    m_TopologyOps.RefineTriangles(surface, data, options.LinearDeflection,
                                  !traits.developable, options.MaxTriangles,
                                  options.TargetEdgeLength);

    Elapsed(clock.Refine, "refine");

    m_Post.SlimNeedles(surface, rings, data, options);

    m_TriangulationOps.UnifyTriangleOrientation(data.Mesh);

    const auto finalStatus = m_Finalizer.Finalize(face, surface, options, rings,
                                                  data, usedPath, status);

    Elapsed(clock.Finalize, "finalize");

    if (std::getenv("BPX_MESH_TRACE") != nullptr)
    {
        std::vector<std::vector<BpxPoint3d>> ringPoints;
        ringPoints.reserve(rings.size());

        for (const BpxNsMeshDetail::RingData& ring : rings)
            ringPoints.push_back(ring.Positions);

        const BpxMeshAcceptance acceptance =
            EvaluateFaceMeshAcceptance(data.Mesh, data.NodeUV, &surface, ringPoints,
                                       options.LinearDeflection);

        std::fprintf(stderr,
                     "[face] id=%d path=%s tris=%zu nodes=%zu minAng=%.1f "
                     "aspect=%.1f chord=%.4f\n",
                     face.Id(), usedPath, data.Mesh.Triangles().size(),
                     data.Mesh.Nodes().size(), acceptance.MinAngleDeg,
                     acceptance.MaxAspect, acceptance.MaxChordDeviation);
    }

    return finalStatus;
}

ParamWindow BpxFaceMeshBuilder::ComputeNativeWindow(
    const BpxTpFace& face,
    const BpxSurface3d& surface,
    BpxEdgeSampler& sampler,
    const ParamWindow& fallback) const
{
    double uMin = std::numeric_limits<double>::infinity();
    double uMax = -uMin;
    double vMin = uMin;
    double vMax = -uMin;

    const auto Accumulate = [&](const BpxTpWire& wire)
    {
        for (std::size_t c = 0; c < wire.CoEdgeCount(); ++c)
        {
            BpxMeshStatus sampleStatus = BpxMeshStatus::Ok;
            const BpxEdgeSamples* samples =
                sampler.EnsureSamples(wire.GetCoEdge(c).GetEdge(),
                                      &sampleStatus);

            if (samples == nullptr)
                continue;

            for (const BpxPoint3d& point : samples->Points)
            {
                double u = 0.0;
                double v = 0.0;

                if (!surface.Project(point, u, v) ||
                    !std::isfinite(u) || !std::isfinite(v))
                {
                    continue;
                }

                uMin = std::min(uMin, u);
                uMax = std::max(uMax, u);
                vMin = std::min(vMin, v);
                vMax = std::max(vMax, v);
            }
        }
    };

    Accumulate(face.OuterWire());

    for (std::size_t i = 0; i < face.InnerWireCount(); ++i)
        Accumulate(face.GetInnerWire(i));

    if (!std::isfinite(uMin) || !std::isfinite(uMax) ||
        !std::isfinite(vMin) || !std::isfinite(vMax) || !(uMax > uMin) ||
        !(vMax > vMin))
    {
        return fallback;
    }

    const double du = uMax - uMin;
    const double dv = vMax - vMin;
    const double margin = 1e-6;

    ParamWindow extended;
    extended.uMin = uMin - du * margin;
    extended.uMax = uMax + du * margin;
    extended.vMin = vMin - dv * margin;
    extended.vMax = vMax + dv * margin;
    return extended;
}


BpxMeshAcceptance BpxMeshFinalizer::Reaccept(
    const BpxSurface3d& surface,
    const BpxMeshOptions& options,
    const std::vector<std::vector<BpxPoint3d>>& ringPoints,
    const FaceData& data) const
{
    return EvaluateFaceMeshAcceptance(data.Mesh, data.NodeUV, &surface,
                                      ringPoints, options.LinearDeflection,
                                      false);
}

void BpxMeshFinalizer::ResetToRingNodes(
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

BpxMesh BpxMeshFinalizer::Finalize(
    const BpxTpFace& face,
    const BpxSurface3d& surface,
    const BpxMeshOptions& options,
    const std::vector<RingData>& rings,
    FaceData& data,
    const char*& usedPath,
    BpxMeshStatus& status) const
{
    // 与路径无关的采纳门禁：收尾翻边/光滑/收缩后再复验一次。
    std::vector<std::vector<BpxPoint3d>> ringPoints;
    ringPoints.reserve(rings.size());

    for (const RingData& ring : rings)
        ringPoints.push_back(ring.Positions);

    BpxMeshAcceptance acceptance = Reaccept(surface, options, ringPoints, data);

    const auto tFinal = std::chrono::steady_clock::now();
    auto last = tFinal;
    const auto Step = [&](const char* tag)
    {
        if (std::getenv("BPX_MESH_TIME") == nullptr)
            return;

        const auto now = std::chrono::steady_clock::now();

        std::fprintf(stderr, "[ftime] id=%d %-14s %.3fs\n", face.Id(), tag,
                     std::chrono::duration<double>(now - last).count());
        last = now;
    };

    Step("reaccept1");

    if (!acceptance.IsValid)
    {
        ResetToRingNodes(rings, data);

        std::vector<RingData> holeRings(rings.begin() + 1, rings.end());

        bool repaired = m_FacetRefiner.RefineTrimmedFacets(
            surface, rings, face, data, 0, options, status);

        Step("refine-trimmed");

        if (!repaired)
        {
            ResetToRingNodes(rings, data);

            repaired = m_TriangulationOps.TriangulateTrimmed(
                surface, face, rings.front(), holeRings, data,
                options.LinearDeflection, status);
        }

        acceptance = repaired ? Reaccept(surface, options, ringPoints, data)
                              : BpxMeshAcceptance();

        Step("reaccept2");

        if (!acceptance.IsValid)
        {
            m_FallbackMesher.BuildParametricFallback(
                face, options.LinearDeflection, options.AngularDeflection,
                options.MaxTriangles, data);
            return data.Mesh;
        }

        usedPath = "validated-repair";
        m_TopologyOps.DropDuplicateTriangles(data.Mesh);

        // 重建网格是"贴着环采样点做扇形连接"：环有多密它就有多密，内部却
        // 一个插点都没有，长弦会超出容差数倍（实测某圆锥面 0.267 vs 容差
        // 0.1）。重建后参数可能和节点对不上（实测按旧 UV 切分完全切不动），
        // 先按位置重新反算一遍 UV，再补弦高切分。
        data.NodeUV.resize(data.Mesh.Nodes().size());

        for (std::size_t i = 0; i < data.Mesh.Nodes().size(); ++i)
        {
            double u = 0.0;
            double v = 0.0;

            if (surface.Project(data.Mesh.Nodes()[i].Point(), u, v))
                data.NodeUV[i] = Point2d{u, v};
        }

        m_TopologyOps.RefineTriangles(surface, data, options.LinearDeflection,
                                      !surface.IsPlanar(), options.MaxTriangles,
                                      options.TargetEdgeLength);

        Step("refine-tri");

        m_TopologyOps.DropDuplicateTriangles(data.Mesh);
        m_TopologyOps.FillAnalyticNormals(surface, data.NodeUV, data.Mesh);
        Step("fillnormals");
    }
    else
    {
        // 质量门禁：拓扑合法但满是细长条（minAng 1°~2°、长宽比 40+ 的
        // ruled/条带网格）的候选，着色会出现明暗条纹。用同样的验收/评分
        // 体系再试一次 Delaunay 插点细化，择优采纳；细化不成立或更差时
        // 保留原候选，绝不让结果变糟。
        const double currentScore =
            ScoreMeshAcceptance(acceptance, options.LinearDeflection);

        // 柱/锥 u 向耳切：直向只有一排三角，长宽比天然很大（细长条是设计要求，
        // 不是缺陷），重建只会把这一排打散，所以不进质量门禁；弦高由
        // RefineTriangles 收住。方格类（含量化后的孔周方格）不在此列——它们
        // 走质量门禁才能把弦高压回容差。
        const bool structural = usedPath == "cylinder-ustrip" ||
                                usedPath == "cone-ustrip";

        const bool poor =
            !structural &&
            (acceptance.MinAngleDeg < 6.0 || acceptance.MaxAspect > 12.0 ||
             (options.LinearDeflection > 0.0 &&
              acceptance.MaxChordDeviation > 1.5 * options.LinearDeflection));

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

                if (std::getenv("BPX_MESH_TRACE") != nullptr)
                    std::fprintf(stderr,
                                 "[final] current=%.3f (tris=%zu ang=%.1f chord=%.4f) "
                                 "repair=%.3f (tris=%zu ang=%.1f chord=%.4f) keep=%s\n",
                                 currentScore, keptTriangles.size(),
                                 acceptance.MinAngleDeg, acceptance.MaxChordDeviation,
                                 alternativeScore, data.Mesh.Triangles().size(),
                                 alternativeAcceptance.MinAngleDeg,
                                 alternativeAcceptance.MaxChordDeviation,
                                 alternativeScore > currentScore ? "repair" : "current");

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

    // 绕序朝向统一：三角绕序必须与 face.Normal（已含面朝向 REVERSED）同向。
    // 各条路径都按自己手里的参考法向定绕序，参考法向一旦取自曲面参数化而
    // 不是面法向，这张面的三角在外表面看就是反的——开了背面剔除的渲染器会
    // 把它整片剔掉，屏幕上只剩另一半，而 STL 双面着色看不出问题。
    // 这里按三角形重心处的面法向统一定符号，一次覆盖所有路径。
    if (data.NodeUV.size() == data.Mesh.Nodes().size())
    {
        std::size_t flipped = 0;

        for (BpxMeshTriangle& triangle : data.Mesh.Triangles())
        {
            if (triangle.A >= data.Mesh.Nodes().size() ||
                triangle.B >= data.Mesh.Nodes().size() ||
                triangle.C >= data.Mesh.Nodes().size())
                continue;

            const BpxPoint3d& pa = data.Mesh.Nodes()[triangle.A].Point();
            const BpxPoint3d& pb = data.Mesh.Nodes()[triangle.B].Point();
            const BpxPoint3d& pc = data.Mesh.Nodes()[triangle.C].Point();

            const BpxVector3d geometric = m_Math.Cross(
                m_Math.Difference(pb, pa), m_Math.Difference(pc, pa));

            if (m_Math.Dot(geometric, geometric) <= 0.0)
                continue;

            const double centerU = (data.NodeUV[triangle.A].x +
                                    data.NodeUV[triangle.B].x +
                                    data.NodeUV[triangle.C].x) / 3.0;
            const double centerV = (data.NodeUV[triangle.A].y +
                                    data.NodeUV[triangle.B].y +
                                    data.NodeUV[triangle.C].y) / 3.0;

            const BpxVector3d reference =
                m_Math.NormalizedOrZero(face.Normal(centerU, centerV));

            if (m_Math.Dot(reference, reference) <= 0.0)
                continue;

            if (m_Math.Dot(reference, geometric) < 0.0)
            {
                std::swap(triangle.B, triangle.C);
                ++flipped;
            }
        }

        if (flipped > 0 && std::getenv("BPX_MESH_TRACE") != nullptr)
            std::fprintf(stderr, "[winding] id=%d flipped=%zu/%zu\n",
                         face.Id(), flipped, data.Mesh.Triangles().size());
    }

    // 路径无关的收尾法向：先按 NodeUV 统一补解析法向（方格/条带/修复路径
    // 此前没有解析法向，几何叉积平均在曲面上会有面片感与明暗方向错；抛光移
    // 动过节点后旧法向也已过期，这里一并
    // 用最终 UV 重算），再由 FinalizeNormals 补零、归一化、方向校验。
    m_TopologyOps.FillAnalyticNormals(surface, data.NodeUV, data.Mesh);
    m_TopologyOps.FinalizeNormals(data.Mesh);
    BpxNsMeshDetail::BuildBoundaryEdges(data.Mesh);
    data.Mesh.SetStatus(BpxMeshStatus::Ok);
    return data.Mesh;
}

// ---- 名义参数域兜底（原 BpxFallbackMesher）----
using BpxNsMeshDetail::FaceData;
using BpxNsMeshDetail::Point2d;

std::uint32_t BpxFallbackMesher::AddNode(const BpxSurface3d& surface,
                                         FaceData& data,
                                         double u,
                                         double v) const
{
    const BpxPoint3d point = surface.Value(u, v);

    if (!m_Math.IsFinite(point))
        return std::numeric_limits<std::uint32_t>::max();

    const std::uint32_t id =
        static_cast<std::uint32_t>(data.Mesh.Nodes().size());
    data.Mesh.Nodes().push_back(BpxMeshNode(point));
    data.NodeUV.push_back(Point2d{u, v, id});
    return id;
}

int BpxFallbackMesher::Segments(int cells) const
{
    return std::max(4, std::min(128, cells));
}

void BpxFallbackMesher::CurvatureCellCounts(
    const BpxSurface3d& surface,
    double u0, double u1,
    double v0, double v1,
    double deflection,
    int& cellsU, int& cellsV) const
{
    cellsU = 8;
    cellsV = 8;

    if (!(u1 > u0) || !(v1 > v0))
        return;

    const int base = 6;
    const double du = (u1 - u0) / static_cast<double>(base);
    const double dv = (v1 - v0) / static_cast<double>(base);

    std::vector<BpxPoint3d> corners;
    corners.reserve(static_cast<std::size_t>((base + 1) * (base + 1)));

    for (int j = 0; j <= base; ++j)
    {
        for (int i = 0; i <= base; ++i)
        {
            const BpxPoint3d point =
                surface.Value(u0 + du * static_cast<double>(i),
                              v0 + dv * static_cast<double>(j));

            if (!m_Math.IsFinite(point))
                return;

            corners.push_back(point);
        }
    }

    const auto Corner = [&](int i, int j) -> const BpxPoint3d&
    {
        return corners[static_cast<std::size_t>(j * (base + 1) + i)];
    };

    double deviationU = 0.0;
    double deviationV = 0.0;

    for (int j = 0; j <= base; ++j)
    {
        for (int i = 0; i < base; ++i)
        {
            const BpxPoint3d mid =
                surface.Value(u0 + du * (static_cast<double>(i) + 0.5),
                              v0 + dv * static_cast<double>(j));

            if (!m_Math.IsFinite(mid))
                return;

            deviationU = std::max(
                deviationU, m_Geometry.ChordDeviation(
                                Corner(i, j), Corner(i + 1, j), mid));
        }
    }

    for (int j = 0; j < base; ++j)
    {
        for (int i = 0; i <= base; ++i)
        {
            const BpxPoint3d mid =
                surface.Value(u0 + du * static_cast<double>(i),
                              v0 + dv * (static_cast<double>(j) + 0.5));

            if (!m_Math.IsFinite(mid))
                return;

            deviationV = std::max(
                deviationV, m_Geometry.ChordDeviation(
                                Corner(i, j), Corner(i, j + 1), mid));
        }
    }

    const auto Required = [&](double deviation) -> int
    {
        if (!std::isfinite(deviation) || !(deviation > 0.0))
            return base;

        if (!(deflection > 1e-12))
            return base * 4;

        const int count = static_cast<int>(
            std::ceil(1.15 * static_cast<double>(base) *
                      std::sqrt(deviation / deflection)));

        return std::max(base, std::min(48, count));
    };

    cellsU = Required(deviationU);
    cellsV = Required(deviationV);
}

bool BpxFallbackMesher::BuildFullDevelopableStrip(
    const BpxTpFace& face,
    const BpxSurface3d& surface,
    FaceData& data,
    double u0, double u1,
    double v0, double v1,
    double linearDeflection) const
{
    if (!(u1 > u0) || !(v1 > v0))
        return false;

    const double scale = std::max({std::abs(u1 - u0), std::abs(v1 - v0),
                                  std::abs(u0), std::abs(v0), 1.0});
    bool straightU = false;
    bool straightV = false;

    if (!m_Traits.IsParameterDirectionStraight(
            surface, u0, u1, v0, v1, scale, straightU, straightV) ||
        straightU == straightV ||
        !m_Traits.IsDevelopableSurface(surface, u0, u1, v0, v1, scale))
    {
        return false;
    }

    int cellsU = 8;
    int cellsV = 8;
    CurvatureCellCounts(surface, u0, u1, v0, v1, linearDeflection,
                        cellsU, cellsV);

    if (straightV)
    {
        const int segments = Segments(cellsU);
        const bool periodic = surface.IsPeriodicU();
        const int columns = periodic ? segments : segments + 1;

        std::vector<std::uint32_t> bottom(columns);
        std::vector<std::uint32_t> top(columns);

        for (int i = 0; i < columns; ++i)
        {
            const double u =
                u0 + (u1 - u0) * static_cast<double>(i) /
                         static_cast<double>(segments);

            bottom[i] = AddNode(surface, data, u, v0);
            top[i] = AddNode(surface, data, u, v1);

            if (bottom[i] == std::numeric_limits<std::uint32_t>::max() ||
                top[i] == std::numeric_limits<std::uint32_t>::max())
            {
                return false;
            }
        }

        for (int i = 0; i < segments; ++i)
        {
            const int next = (i + 1) % columns;
            const double ua =
                u0 + (u1 - u0) * static_cast<double>(i) /
                         static_cast<double>(segments);
            const double ub =
                u0 + (u1 - u0) * static_cast<double>(i + 1) /
                         static_cast<double>(segments);
            const double centerU = 0.5 * (ua + ub);
            const BpxVector3d reference = m_Math.NormalizedOrZero(
                face.Normal(centerU, 0.5 * (v0 + v1)));

            if (m_Math.Dot(reference, reference) <= 0.0)
                return false;

            m_TopologyOps.AppendTriangle(data.Mesh, bottom[i], bottom[next],
                                         top[next], reference);
            m_TopologyOps.AppendTriangle(data.Mesh, bottom[i], top[next],
                                         top[i], reference);
        }
    }
    else
    {
        const int segments = Segments(cellsV);
        const bool periodic = surface.IsPeriodicV();
        const int columns = periodic ? segments : segments + 1;

        std::vector<std::uint32_t> low(columns);
        std::vector<std::uint32_t> high(columns);

        for (int i = 0; i < columns; ++i)
        {
            const double v =
                v0 + (v1 - v0) * static_cast<double>(i) /
                         static_cast<double>(segments);

            low[i] = AddNode(surface, data, u0, v);
            high[i] = AddNode(surface, data, u1, v);

            if (low[i] == std::numeric_limits<std::uint32_t>::max() ||
                high[i] == std::numeric_limits<std::uint32_t>::max())
            {
                return false;
            }
        }

        for (int i = 0; i < segments; ++i)
        {
            const int next = (i + 1) % columns;
            const double va =
                v0 + (v1 - v0) * static_cast<double>(i) /
                         static_cast<double>(segments);
            const double vb =
                v0 + (v1 - v0) * static_cast<double>(i + 1) /
                         static_cast<double>(segments);
            const double centerV = 0.5 * (va + vb);
            const BpxVector3d reference = m_Math.NormalizedOrZero(
                face.Normal(0.5 * (u0 + u1), centerV));

            if (m_Math.Dot(reference, reference) <= 0.0)
                return false;

            m_TopologyOps.AppendTriangle(data.Mesh, low[i], high[i],
                                         high[next], reference);
            m_TopologyOps.AppendTriangle(data.Mesh, low[i], high[next],
                                         low[next], reference);
        }
    }

    if (data.Mesh.Triangles().empty())
        return false;

    m_TopologyOps.FillAnalyticNormals(surface, data.NodeUV, data.Mesh);
    return true;
}

void BpxFallbackMesher::ExpandDomainFromWires(
    const BpxTpFace& face,
    const BpxSurface3d& surface,
    double& uMin, double& uMax,
    double& vMin, double& vMax) const
{
    double wireUMin = std::numeric_limits<double>::infinity();
    double wireUMax = -wireUMin;
    double wireVMin = wireUMin;
    double wireVMax = -wireUMin;
    bool valid = true;

    const BpxTpWire& outerWire = face.OuterWire();
    const int samplesPerEdge = 8;

    for (std::size_t c = 0; c < outerWire.CoEdgeCount() && valid; ++c)
    {
        const BpxTpCoEdge& coEdge = outerWire.GetCoEdge(c);
        const BpxTpEdge& edge = coEdge.GetEdge();
        const bool sameSense = coEdge.Orientation() == edge.Orientation();
        const double from =
            sameSense ? edge.FirstParameter() : edge.LastParameter();
        const double to =
            sameSense ? edge.LastParameter() : edge.FirstParameter();

        for (int k = 0; k <= samplesPerEdge; ++k)
        {
            const double parameter =
                from + (to - from) *
                           (static_cast<double>(k) /
                            static_cast<double>(samplesPerEdge));

            double u = 0.0;
            double v = 0.0;

            if (!surface.Project(edge.Curve().Value(parameter), u, v) ||
                !std::isfinite(u) || !std::isfinite(v))
            {
                valid = false;
                break;
            }

            wireUMin = std::min(wireUMin, u);
            wireUMax = std::max(wireUMax, u);
            wireVMin = std::min(wireVMin, v);
            wireVMax = std::max(wireVMax, v);
        }
    }

    if (!valid || !std::isfinite(wireUMin) || !std::isfinite(wireVMin))
        return;

    if (surface.IsPeriodicU())
    {
        const double width = uMax - uMin;
        uMin = wireUMin;
        uMax = uMin + width;
    }
    else
    {
        uMin = std::min(uMin, wireUMin);
        uMax = std::max(uMax, wireUMax);
    }

    if (surface.IsPeriodicV())
    {
        const double width = vMax - vMin;
        vMin = wireVMin;
        vMax = vMin + width;
    }
    else
    {
        vMin = std::min(vMin, wireVMin);
        vMax = std::max(vMax, wireVMax);
    }
}

bool BpxFallbackMesher::BuildParametricFallback(
    const BpxTpFace& face,
    double linearDeflection,
    double angularDeflection,
    std::size_t maxTriangles,
    FaceData& data) const
{
    const BpxSurface3d& surface = face.Surface();

    data.Mesh.Clear();
    data.NodeUV.clear();

    double uMin = 0.0;
    double uMax = 1.0;
    double vMin = 0.0;
    double vMax = 1.0;
    surface.ParameterDomain(uMin, uMax, vMin, vMax);

    if (!std::isfinite(uMin) || !std::isfinite(uMax) ||
        !std::isfinite(vMin) || !std::isfinite(vMax) ||
        !(uMax > uMin) || !(vMax > vMin))
    {
        data.Mesh.SetStatus(BpxMeshStatus::UnsupportedSurface);
        return false;
    }

    ExpandDomainFromWires(face, surface, uMin, uMax, vMin, vMax);

    if (!(uMax > uMin) || !(vMax > vMin))
    {
        data.Mesh.SetStatus(BpxMeshStatus::DegenerateBoundary);
        return false;
    }

    if (BuildFullDevelopableStrip(face, surface, data, uMin, uMax, vMin, vMax,
                                  linearDeflection))
    {
        m_TopologyOps.DropDuplicateTriangles(data.Mesh);
        m_TopologyOps.RefineTriangles(surface, data, linearDeflection,
                                      false, maxTriangles, 0.0);
        m_TriangulationOps.UnifyTriangleOrientation(data.Mesh);
        m_TopologyOps.FinalizeNormals(data.Mesh);
        BpxNsMeshDetail::BuildBoundaryEdges(data.Mesh);
        data.Mesh.SetStatus(BpxMeshStatus::UntrimmedFallback);

        return true;
    }

    const int resolution = CurvatureGridResolution(
        surface, uMin, uMax, vMin, vMax, linearDeflection,
        angularDeflection, 8, 128, maxTriangles);

    const std::size_t columns = static_cast<std::size_t>(resolution) + 1;
    std::vector<std::uint32_t> index(columns * columns,
                                     std::numeric_limits<std::uint32_t>::max());

    for (int i = 0; i <= resolution; ++i)
    {
        const double u = uMin + (uMax - uMin) *
                                    (static_cast<double>(i) /
                                     static_cast<double>(resolution));

        for (int j = 0; j <= resolution; ++j)
        {
            const double v = vMin + (vMax - vMin) *
                                        (static_cast<double>(j) /
                                         static_cast<double>(resolution));

            const BpxPoint3d point = surface.Value(u, v);

            if (!m_Math.IsFinite(point))
                continue;

            const std::uint32_t id =
                static_cast<std::uint32_t>(data.Mesh.Nodes().size());

            data.Mesh.Nodes().push_back(BpxMeshNode(point));
            data.NodeUV.push_back(Point2d{u, v, id});
            index[static_cast<std::size_t>(i) * columns +
                  static_cast<std::size_t>(j)] = id;
        }
    }

    for (int i = 0; i < resolution; ++i)
    {
        for (int j = 0; j < resolution; ++j)
        {
            const std::uint32_t a =
                index[static_cast<std::size_t>(i) * columns +
                      static_cast<std::size_t>(j)];
            const std::uint32_t b =
                index[static_cast<std::size_t>(i + 1) * columns +
                      static_cast<std::size_t>(j)];
            const std::uint32_t c =
                index[static_cast<std::size_t>(i + 1) * columns +
                      static_cast<std::size_t>(j + 1)];
            const std::uint32_t d =
                index[static_cast<std::size_t>(i) * columns +
                      static_cast<std::size_t>(j + 1)];

            if (a == std::numeric_limits<std::uint32_t>::max() ||
                b == std::numeric_limits<std::uint32_t>::max() ||
                c == std::numeric_limits<std::uint32_t>::max() ||
                d == std::numeric_limits<std::uint32_t>::max())
            {
                continue;
            }

            const double uCenter =
                uMin + (uMax - uMin) *
                           ((static_cast<double>(i) + 0.5) /
                            static_cast<double>(resolution));
            const double vCenter =
                vMin + (vMax - vMin) *
                           ((static_cast<double>(j) + 0.5) /
                            static_cast<double>(resolution));

            const BpxVector3d reference =
                m_Math.NormalizedOrZero(face.Normal(uCenter, vCenter));

            m_TopologyOps.AppendTriangle(data.Mesh, a, b, c, reference);
            m_TopologyOps.AppendTriangle(data.Mesh, a, c, d, reference);
        }
    }

    if (data.Mesh.Triangles().empty())
    {
        data.Mesh.Clear();
        data.Mesh.SetStatus(BpxMeshStatus::Empty);
        return false;
    }

    m_TopologyOps.FillAnalyticNormals(surface, data.NodeUV, data.Mesh);
    m_TopologyOps.DropDuplicateTriangles(data.Mesh);
    m_TopologyOps.FinalizeNormals(data.Mesh);
    BpxNsMeshDetail::BuildBoundaryEdges(data.Mesh);
    data.Mesh.SetStatus(BpxMeshStatus::UntrimmedFallback);
    return true;
}


}  // namespace BpxNsMesh

namespace BpxNsMeshDetail
{
bool BuildParametricFallback(
    const BpxTpFace& face,
    double linearDeflection,
    BpxFaceMesh& mesh
){
    // 非平面/非圆柱曲面：整张参数 patch 的通用 fallback。此处不做线框裁剪，
    // 目的是让 NURBS/Bézier/球/圆环/旋转面等产出几何，而不是静默空面。
    double uMin = 0.0;
    double uMax = 1.0;
    double vMin = 0.0;
    double vMax = 1.0;

    face.Surface().ParameterDomain(uMin, uMax, vMin, vMax);

    if (!std::isfinite(uMin) || !std::isfinite(uMax) ||
        !std::isfinite(vMin) || !std::isfinite(vMax) ||
        !(uMax > uMin) || !(vMax > vMin))
    {
        mesh.Status = BpxMeshStatus::UnsupportedSurface;
        return false;
    }

    // 分辨率跟随线性容差（1/linearDeflection），夹到 [8,64]。
    // 对 0.1 的默认容差得到 10×10 个格子；这是性能与可见质量的折中。
    double requested = std::ceil(1.0 / linearDeflection);
    int resolution = 64;

    if (std::isfinite(requested))
    {
        resolution = static_cast<int>(
            std::min(64.0, std::max(8.0, requested)));
    }

    const std::size_t columns =
        static_cast<std::size_t>(resolution) + 1;
    const std::size_t gridCount = columns * columns;

    mesh.Nodes.clear();
    mesh.Nodes.reserve(gridCount);

    std::vector<unsigned char> valid(gridCount, 0);

    const std::uint32_t invalidIndex =
        std::numeric_limits<std::uint32_t>::max();

    std::vector<std::uint32_t> nodeIndex(gridCount, invalidIndex);

    for (int i = 0; i <= resolution; ++i)
    {
        const double u = uMin + (uMax - uMin) *
            (static_cast<double>(i) / static_cast<double>(resolution));

        for (int j = 0; j <= resolution; ++j)
        {
            const double v = vMin + (vMax - vMin) *
                (static_cast<double>(j) /
                 static_cast<double>(resolution));

            const BpxPoint3d point = face.Surface().Value(u, v);

            if (!std::isfinite(point.X()) ||
                !std::isfinite(point.Y()) ||
                !std::isfinite(point.Z()))
            {
                continue;
            }

            const std::size_t index =
                static_cast<std::size_t>(i) * columns +
                static_cast<std::size_t>(j);

            valid[index] = 1;
            nodeIndex[index] =
                static_cast<std::uint32_t>(mesh.Nodes.size());
            mesh.Nodes.push_back(point);
        }
    }

    const auto appendTriangle = [&](std::uint32_t a,
                                    std::uint32_t b,
                                    std::uint32_t c,
                                    const BpxVector3d& normal)
    {
        const BpxVector3d ab = Difference(mesh.Nodes[b], mesh.Nodes[a]);
        const BpxVector3d ac = Difference(mesh.Nodes[c], mesh.Nodes[a]);

        const BpxVector3d geometric(
            ab.Y() * ac.Z() - ab.Z() * ac.Y(),
            ab.Z() * ac.X() - ab.X() * ac.Z(),
            ab.X() * ac.Y() - ab.Y() * ac.X());

        const double areaSquared = Dot(geometric, geometric);

        if (!std::isfinite(areaSquared) || !(areaSquared > 1e-24))
            return;

        if (Dot(geometric, normal) < 0.0)
            std::swap(b, c);

        mesh.Triangles.push_back(BpxMeshTriangle{a, b, c});
    };

    for (int i = 0; i < resolution; ++i)
    {
        const double uCenter = uMin + (uMax - uMin) *
            ((static_cast<double>(i) + 0.5) /
             static_cast<double>(resolution));

        for (int j = 0; j < resolution; ++j)
        {
            const std::size_t i00 =
                static_cast<std::size_t>(i) * columns +
                static_cast<std::size_t>(j);
            const std::size_t i10 =
                static_cast<std::size_t>(i + 1) * columns +
                static_cast<std::size_t>(j);
            const std::size_t i01 =
                static_cast<std::size_t>(i) * columns +
                static_cast<std::size_t>(j + 1);
            const std::size_t i11 =
                static_cast<std::size_t>(i + 1) * columns +
                static_cast<std::size_t>(j + 1);

            if (valid[i00] == 0 || valid[i10] == 0 ||
                valid[i01] == 0 || valid[i11] == 0)
            {
                continue;
            }

            const double vCenter = vMin + (vMax - vMin) *
                ((static_cast<double>(j) + 0.5) /
                 static_cast<double>(resolution));

            const BpxVector3d normal = face.Normal(uCenter, vCenter);

            appendTriangle(nodeIndex[i00], nodeIndex[i10],
                           nodeIndex[i11], normal);
            appendTriangle(nodeIndex[i00], nodeIndex[i11],
                           nodeIndex[i01], normal);
        }
    }

    if (mesh.Triangles.empty())
    {
        mesh.Nodes.clear();
        mesh.Status = BpxMeshStatus::Empty;
        return false;
    }

    mesh.Status = BpxMeshStatus::UntrimmedFallback;
    return true;
}
}  // namespace BpxNsMeshDetail

