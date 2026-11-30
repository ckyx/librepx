/**
 * @file BpxFaceMeshBuilder.cpp
 * @brief 单面网格主入口：窗口、环、候选派发与择优编排
 *
 * 具体算法都在各自的网格器/后处理类里；本文件只负责编排与候选评分。
 * 后处理（边界硬约束、内部质量优化）在 BpxFaceMeshRefiner.cpp。
 */

#include "BpxFaceMeshBuilder.h"

#include "BpxMeshBoundary.h"
#include "BpxMeshRobust.h"
#include "BpxMeshSampling.h"
#include "BpxMeshTriangulate.h"
#include "BpxSurface3d.h"
#include "BpxTpCoEdge.h"
#include "BpxTpEdge.h"
#include "BpxTpFace.h"
#include "BpxTpWire.h"

#include <algorithm>
#include <array>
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

namespace bpx::mesh
{
using detail::FaceData;
using detail::ParamWindow;
using detail::Point2d;
using detail::RingData;

constexpr std::uint32_t kInvalidNode = 0xFFFFFFFFu;

const std::vector<Point2d>& BpxFaceMeshBuilder::StructureUvOf(
    const RingData& ring) const
{
    return ring.StructureUV();
}

double BpxFaceMeshBuilder::Cross2(const Point2d& a,
                                  const Point2d& b,
                                  const Point2d& c) const
{
    return 2.0 * m_Geometry.SignedArea2D(a, b, c);
}

BpxMesh BpxFaceMeshBuilder::BuildFaceMesh(const BpxTpFace& face,
                                          const BpxFaceMeshOptions& options,
                                          BpxEdgeSampler& sampler) const
{
    const FaceMeshSession session(options);
    FaceData data;

    const BpxSurface3d& surface = face.Surface();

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

    // 面级能力描述子：只在这里采样一次，后面所有分支共享同一份结论。
    SurfaceTraits traits;

    {
        const std::vector<Point2d>& nativeUv = StructureUvOf(rings.front());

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

    // 平面/几何共面的 NURBS 面优先走平面坐标网格：不依赖可能严重畸变的
    // 曲面 UV。简单四边形（<=4 边界点）会在此返回 false，仍走 2 三角形路径。
    const std::size_t flatNodeMark = data.Mesh.Nodes().size();
    const std::size_t flatTriMark = data.Mesh.Triangles().size();

    bool flatBuilt = rings.front().UVValid &&
                     m_PlanarMesher.BuildPlanarProjectedMesh(face, surface, rings, data,
                                              options.LinearDeflection, status);

    // 平面区域的边界只在对边采到点时（142mm 方板：33 点 + 2 点），耳切出来是
    // 一排 71mm 长的细三角。这里按"最大边 / 环上中位边长"判断，超标就用通用的
    // 最长边二分细化重建（仍从环节点出发，边界与接缝不变）。
    if (flatBuilt)
    {
        const double median = RingMedianBoundaryEdge(rings);
        const double maxEdge = MaxEdgeFrom(data.Mesh, flatTriMark);

        if (median > 0.0 && maxEdge > 3.0 * median)
        {
            RefineLongInteriorEdges(surface, data, flatTriMark, flatNodeMark,
                                    2.5 * median, 4,
                                    options.MaxTriangles);
        }

        FinishPathMesh(surface, data, options, traits.developable);

        return data.Mesh;
    }

    const bool planar = traits.planar;
    bool built = false;
    const char* usedPath = "fallback";

    if (!rings.front().UVValid)
    {
        built = false;
    }
    else if (planar)
    {
        const std::size_t planarNodeMark = data.Mesh.Nodes().size();
        const std::size_t planarTriMark = data.Mesh.Triangles().size();
        const std::size_t planarUvMark = data.NodeUV.size();

        const std::vector<RingData> planarHoles(rings.begin() + 1, rings.end());

        built = m_PlanarMesher.BuildPlanar(face, surface, rings.front(), planarHoles, data,
                            options.LinearDeflection, status);
        if (!built)
        {
            data.Mesh.SetStatus(status);
            return data.Mesh;
        }

        // 平面条带：一条边界被采样成 30+ 点、对边只有 2 点时，ear clip 出来
        // 就是一排 4mm x 71mm 的细长条（142mm 方板只剩 64 个三角，全 <15°）。
        // 这里按"网格最大边 / 环上中位边长"判断，超标就交给通用的最长边二分
        // 细化（边界复用环节点，拓扑与接缝都不变），失败再退回 ear clip。
        {
            const double median = RingMedianBoundaryEdge(rings);
            const double maxEdge = MaxEdgeFrom(data.Mesh, planarTriMark);

            bool refined = false;

            if (median > 0.0 && maxEdge > 4.0 * median &&
                maxEdge > 3.0 * options.LinearDeflection)
            {
                data.Mesh.Nodes().resize(planarNodeMark);
                data.Mesh.Triangles().resize(planarTriMark);
                data.NodeUV.resize(planarUvMark);

                if (m_FacetRefiner.RefineTrimmedFacets(surface, rings, face, data, 0,
                                        options, status))
                {
                    refined = true;
                    usedPath = "planar-refine";
                }
                else
                {
                    data.Mesh.Nodes().resize(planarNodeMark);
                    data.Mesh.Triangles().resize(planarTriMark);
                    data.NodeUV.resize(planarUvMark);

                    m_PlanarMesher.BuildPlanar(face, surface, rings.front(), planarHoles,
                                data, options.LinearDeflection, status);
                }
            }

            if (!refined && face.InnerWireCount() > 0)
            {
                m_PlanarMesher.RefinePlanarHoles(data, surface, rings.front(), planarHoles);
            }
        }

        FinishPathMesh(surface, data, options, traits.developable);

        return data.Mesh;
    }
    else
    {
        // 候选派发：每种生成路径只产出候选，由同一套验收与评分择优；调用
        // 顺序只在分数并列时起作用。
        built = BuildBestCandidate(face, surface, rings, data, options, traits,
                                   status, usedPath);
    }
    if (!built)
    {
        // 裁剪失败或参数域退化：退回整张名义 patch，并明确标记为近似
        m_FallbackMesher.BuildParametricFallback(face, options.LinearDeflection,
                                options.AngularDeflection,
                                options.MaxTriangles, data);
        return data.Mesh;
    }

    // 环节点必须落在网格边界上：先补点，补不上就整体重网格，再不行走参数化兜底。
    if (!RepairRingBoundary(face, surface, rings, data, options, status, usedPath))
        return data.Mesh;
    m_TopologyOps.DropDuplicateTriangles(data.Mesh);

    // 局部质量优化：内部顶点做 Laplacian 光滑并投影回曲面，内部边做"最大化
    // 最小角"的翻边。裁剪环上的节点一律不动，所以拓扑、接缝、孔洞都不变。
    RefineFaceInterior(surface, rings, data, options);

    m_TopologyOps.SplitThinTriangles(surface, data, options.LinearDeflection,
                       !traits.developable, options.MaxTriangles);
    m_TriangulationOps.UnifyTriangleOrientation(data.Mesh);

    return m_Finalizer.Finalize(face, surface, options, rings, data,
                                       usedPath, status);
}

bool BpxFaceMeshBuilder::BuildBestCandidate(
    const BpxTpFace& face,
    const BpxSurface3d& surface,
    std::vector<detail::RingData>& rings,
    detail::FaceData& data,
    const BpxFaceMeshOptions& options,
    const SurfaceTraits& traits,
    BpxMeshStatus& status,
    const char*& usedPath) const
{
    // 参数域退化（宽度贴着反算噪声）时没有任何候选有意义，直接交兜底。
    double widthU = 0.0;
    double widthV = 0.0;
    const double scale =
        m_TopologyOps.BoundingWidth(StructureUvOf(rings.front()), widthU, widthV);

    // 参数空间的结构判定容差。pcurve 与 `Project` 反算之间存在约 1e-9
    // 量级的相对噪声（同一根 u/v 等值线上的采样点会差出几个 1e-9），
    // 用 1e-9 会把它们误判成"内部点"，从而把整张面推出结构化网格路径。
    // 取 1e-6·尺度：远小于任何真实采样间距（最短约 1e-2），但足以吸收
    // 反算噪声。
    const double eps = std::max(1e-9, 1e-6 * std::max(scale, 1.0));

    if (widthU > eps && widthV > eps)
    {
        const std::vector<RingData> holes(rings.begin() + 1, rings.end());

        // 基线（环节点表）在每次候选之前恢复：不同网格器对数据的假设不同，
        // 有的追加、有的整表重建，用尺寸标记做差量会踩到越界（ruled 重建
        // 节点表后 NodeUV 会比标记还短）。
        const auto baseNodes = data.Mesh.Nodes();
        const auto baseTriangles = data.Mesh.Triangles();
        const auto baseUvs = data.NodeUV;
        const auto baseNormals = data.Mesh.Normals();

        const auto RestoreBase = [&]()
        {
            data.Mesh.Nodes() = baseNodes;
            data.Mesh.Triangles() = baseTriangles;
            data.NodeUV = baseUvs;
            data.Mesh.Normals() = baseNormals;
        };

        // 裁剪环耳切 + 最长边二分细化：拓扑由耳切保证（边界就是裁剪环），
        // 质量由细化保证（长边逐轮劈半、内部点摊匀）。带孔、非矩形、
        // 螺旋裁剪一律适用，是"不认结构"的稳定兜底。
        const std::vector<const RingData*> ringPointers = [&]()
        {
            std::vector<const RingData*> pointers;
            pointers.reserve(rings.size());

            for (const RingData& ring : rings)
                pointers.push_back(&ring);

            return pointers;
        }();

        const auto tryTrimRefine = [&]()
        {
            const std::size_t tri0 = data.Mesh.Triangles().size();
            const std::size_t node0 = data.Mesh.Nodes().size();
            const std::size_t uv0 = data.NodeUV.size();
            const std::size_t normal0 = data.Mesh.Normals().size();

            const auto Undo = [&]()
            {
                data.Mesh.Nodes().resize(node0);
                data.Mesh.Triangles().resize(tri0);
                data.NodeUV.resize(uv0);
                data.Mesh.Normals().resize(normal0);
                return false;
            };

            // 新算法优先：参数域 Delaunay + 约束边打进三角网。它拒绝的面
            // （例如 u 周期闭合的整圈圆柱、接缝两侧被当成相距一整圈的两块）
            // 仍交给旧的耳切兜底，避免退到"整张未裁剪 patch"。
            if (!m_FacetRefiner.RefineTrimmedFacets(surface, rings, face, data, tri0,
                                     options, status))
            {
                Undo();

                if (!m_TriangulationOps.TriangulateTrimmed(surface, face, rings.front(), holes,
                                        data, options.LinearDeflection,
                                        status))
                {
                    return Undo();
                }
            }

            if (!m_TriangulationOps.CoversRingNodes(ringPointers, data.Mesh, tri0))
            {

                return Undo();
            }

            m_TopologyOps.FillAnalyticNormals(surface, data.NodeUV, data.Mesh);
            return true;
        };

        // 直纹/可展面（圆柱、圆锥、拉伸面）先判断哪一参数方向是直线族。
        // 一个方向笔直、另一个方向弯曲时，优先用两条边界连成条带；条带
        // 拓扑不适用（非矩形裁剪/带孔）时，退化为只用裁剪环边界点的耳切，
        // 仍然不沿直方向补内部行。只有双曲率面才走质量 lattice。
        const bool straightU = traits.straightU;
        const bool straightV = traits.straightV;

        // 所有生成路径都只产出候选，由同一套验收与评分决定谁被采纳；
        // 这里的调用顺序只在分数并列时起作用，不再决定"是否被尝试"。
        struct FaceCandidate
        {
            double Score = -std::numeric_limits<double>::max();
            const char* Path = "";
            std::vector<BpxMeshNode> Nodes;
            std::vector<BpxMeshTriangle> Triangles;
            std::vector<Point2d> Uvs;
        };

        FaceCandidate best;

        std::vector<std::vector<BpxPoint3d>> ringPoints;
        ringPoints.reserve(ringPointers.size());

        for (const RingData* ring : ringPointers)
            ringPoints.push_back(ring->Positions);

        // 每个候选都从同一基线出发；成功的候选过统一验收与评分，只有分数
        // 更高的才被记住（整表快照，不做差量）。调用顺序只在分数并列时
        // 起作用，不再决定"是否被尝试"。
        const auto Try = [&](const char* path, auto&& build)
        {
            RestoreBase();

            if (!build())
                return;

            // 环段只作诊断：规则 UV 网格可以把共线的环采样点折进格线，
            // 硬性拦截会把合格候选打成兜底网格。
            const BpxMeshAcceptance acceptance =
                EvaluateFaceMeshAcceptance(data.Mesh, data.NodeUV,
                                           &surface, ringPoints,
                                           options.LinearDeflection,
                                           false);

            const double score =
                ScoreMeshAcceptance(acceptance, options.LinearDeflection);

            if (score > best.Score)
            {
                best.Score = score;
                best.Path = path;
                best.Nodes = data.Mesh.Nodes();
                best.Triangles = data.Mesh.Triangles();
                best.Uvs = data.NodeUV;
            }
        };

        // 通用引擎：参数域约束 Delaunay，不认面型，任何裁剪形态都跑一次。
        Try("trimrefine", [&]() { return tryTrimRefine(); });

        // 结构化特化：只有域可判定为规则时才有意义（矩形域、直纹带、平面投影）。
        if (holes.empty())
        {
            Try("structured", [&]() {
                return m_TopologyOps.BuildStructuredGrid(
                    face, surface, rings.front(), data, eps, options);
            });

            if (straightU != straightV)
            {
                Try("ruled", [&]() {
                    return m_RuledMesher.BuildRuledStrip(
                        face, surface, rings.front(), data, straightU,
                        detail::LengthEpsilon(scale));
                });
            }

            Try("gridclip", [&]() {
                return m_ClippedBandGridMesher.BuildClippedBandGrid(
                    face, surface, rings.front(), data, options, status);
            });

            Try("coons", [&]() {
                return m_CoonsBandMesher.BuildCoonsBandMesh(
                    face, surface, rings.front(), data, options, status);
            });
        }

        if (straightU || straightV)
        {
            Try("ruled-column", [&]() {
                return m_RuledMesher.BuildRuledColumnMesh(
                    face, surface, rings.front(), holes, data, straightU,
                    detail::LengthEpsilon(scale), options, status);
            });
        }

        Try("bandgrid", [&]() {
            return m_TrimmedBandGridMesher.BuildTrimmedBandGrid(
                face, surface, rings.front(), holes, data, options, status);
        });

        Try("patchgrid", [&]() {
            return m_PatchGridMesher.BuildParametricPatchGrid(
                face, surface, rings.front(), holes, data, status);
        });

        Try("earclip", [&]() {
            return m_TriangulationOps.TriangulateTrimmed(
                surface, face, rings.front(), holes, data,
                options.LinearDeflection, status);
        });

        // 带孔面的专用路径：列式结构网格与原环缝，只在有内环时有意义。
        if (!holes.empty())
        {
            Try("colgrid", [&]() {
                return m_ColumnBandGridMesher.BuildColumnBandGridMesh(
                    face, surface, rings.front(), holes, data, options, status);
            });

            Try("annstitch", [&]() {
                return m_AnnulusStitchMesher.BuildAnnulusStitchMesh(
                    face, surface, rings.front(), holes, data, options, status);
            });
        }

        if (best.Path[0] != '\0')
        {
            data.Mesh.Nodes() = std::move(best.Nodes);
            data.Mesh.Triangles() = std::move(best.Triangles);
            data.NodeUV = std::move(best.Uvs);

            // 这里不再补一道 BandTopologyClean 后置门：ScoreMeshAcceptance 对
            // 不合法网格返回 -inf，而 IsValid 已经要求 DirectedDuplicates 与
            // NonManifoldEdges 为 0（与 BandTopologyClean 判的两件事同义），
            // 所以能拿到分数的候选必然过门；再加一道只会杀掉好候选。
            usedPath = best.Path;

            return true;
        }
    }

    return false;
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

double BpxFaceMeshBuilder::MaxEdgeFrom(const BpxMesh& mesh,
                                       std::size_t triStart) const
{
    const std::vector<BpxMeshTriangle>& triangles = mesh.Triangles();
    const std::vector<BpxMeshNode>& nodes = mesh.Nodes();

    double longest = 0.0;

    for (std::size_t t = triStart; t < triangles.size(); ++t)
    {
        const BpxMeshTriangle& tri = triangles[t];

        if (tri.A >= nodes.size() || tri.B >= nodes.size() ||
            tri.C >= nodes.size())
            continue;

        const BpxPoint3d& a = nodes[tri.A].Point();
        const BpxPoint3d& b = nodes[tri.B].Point();
        const BpxPoint3d& c = nodes[tri.C].Point();

        longest = std::max(longest, m_Math.Distance(a, b));
        longest = std::max(longest, m_Math.Distance(b, c));
        longest = std::max(longest, m_Math.Distance(c, a));
    }

    return longest;
}
void BpxFaceMeshBuilder::SplitMarkedEdges(
    FaceData& data,
    std::size_t triStart,
    const std::unordered_map<std::uint64_t, std::uint32_t>& midpoints) const
{
    const std::uint32_t none = std::numeric_limits<std::uint32_t>::max();
    const std::vector<BpxMeshTriangle>& triangles = data.Mesh.Triangles();

    const auto Make = [](std::uint32_t a, std::uint32_t b,
                         std::uint32_t c) -> BpxMeshTriangle
    {
        BpxMeshTriangle tri;
        tri.A = a;
        tri.B = b;
        tri.C = c;
        return tri;
    };

    std::vector<BpxMeshTriangle> rebuilt;
    rebuilt.reserve(triangles.size() + midpoints.size() * 3);

    for (std::size_t t = 0; t < triStart && t < triangles.size(); ++t)
        rebuilt.push_back(triangles[t]);

    for (std::size_t t = triStart; t < triangles.size(); ++t)
    {
        const BpxMeshTriangle& tri = triangles[t];
        const std::uint32_t ids[3] = {tri.A, tri.B, tri.C};
        std::uint32_t m[3] = {none, none, none};

        for (int e = 0; e < 3; ++e)
        {
            const auto it = midpoints.find(
                m_Keys.UndirectedEdge(ids[e], ids[(e + 1) % 3]));

            if (it != midpoints.end())
                m[e] = it->second;
        }

        const int count = (m[0] != none ? 1 : 0) + (m[1] != none ? 1 : 0) +
                          (m[2] != none ? 1 : 0);

        if (count == 0)
        {
            rebuilt.push_back(tri);
        }
        else if (count == 1)
        {
            for (int i = 0; i < 3; ++i)
            {
                if (m[i] == none)
                    continue;

                const std::uint32_t a = ids[i];
                const std::uint32_t b = ids[(i + 1) % 3];
                const std::uint32_t c = ids[(i + 2) % 3];

                rebuilt.push_back(Make(a, m[i], c));
                rebuilt.push_back(Make(m[i], b, c));
            }
        }
        else if (count == 2)
        {
            if (m[0] != none && m[1] != none)
            {
                rebuilt.push_back(Make(ids[0], m[0], ids[2]));
                rebuilt.push_back(Make(m[0], ids[1], m[1]));
                rebuilt.push_back(Make(m[0], m[1], ids[2]));
            }
            else if (m[0] != none)
            {
                rebuilt.push_back(Make(ids[0], m[0], m[2]));
                rebuilt.push_back(Make(m[0], ids[1], ids[2]));
                rebuilt.push_back(Make(m[0], ids[2], m[2]));
            }
            else
            {
                rebuilt.push_back(Make(ids[0], ids[1], m[1]));
                rebuilt.push_back(Make(ids[0], m[1], m[2]));
                rebuilt.push_back(Make(m[2], m[1], ids[2]));
            }
        }
        else
        {
            rebuilt.push_back(Make(ids[0], m[0], m[2]));
            rebuilt.push_back(Make(m[0], ids[1], m[1]));
            rebuilt.push_back(Make(m[1], ids[2], m[2]));
            rebuilt.push_back(Make(m[0], m[1], m[2]));
        }
    }

    data.Mesh.Triangles().swap(rebuilt);
}

bool BpxFaceMeshBuilder::RefineLongInteriorEdges(
    const BpxSurface3d& surface,
    FaceData& data,
    std::size_t triStart,
    std::size_t ringNodeCount,
    double target,
    int rounds,
    std::size_t maxTriangles) const
{
    if (!(target > 0.0) || rounds <= 0)
        return false;

    const std::size_t triangleBudget =
        maxTriangles > 0 ? maxTriangles : 20000;
    bool changed = false;

    for (int round = 0; round < rounds; ++round)
    {
        if (data.Mesh.Triangles().size() > triangleBudget)
            break;

        const std::vector<BpxMeshTriangle>& triangles = data.Mesh.Triangles();
        const std::vector<BpxMeshNode> nodes = data.Mesh.Nodes();

        std::unordered_map<std::uint64_t, int> edgeUses;

        for (std::size_t t = triStart; t < triangles.size(); ++t)
        {
            const BpxMeshTriangle& tri = triangles[t];
            const std::uint32_t ids[3] = {tri.A, tri.B, tri.C};

            for (int e = 0; e < 3; ++e)
                ++edgeUses[m_Keys.UndirectedEdge(ids[e], ids[(e + 1) % 3])];
        }

        std::unordered_map<std::uint64_t, std::uint32_t> midpoints;

        for (const auto& entry : edgeUses)
        {
            if (entry.second != 2)
                continue;

            const std::uint32_t a =
                static_cast<std::uint32_t>(entry.first >> 32);
            const std::uint32_t b =
                static_cast<std::uint32_t>(entry.first & 0xffffffffu);

            if (a >= nodes.size() || b >= nodes.size())
                continue;

            if (a < ringNodeCount || b < ringNodeCount)
                continue;

            if (m_Math.Distance(nodes[a].Point(), nodes[b].Point()) <= target)
                continue;

            // 平面路径的 NodeUV 是平面框架坐标而非曲面参数（BpxPlanarMesher
            // 会把环节点 UV 换成投影坐标），直接拿 UV 中点去 surface.Value
            // 会把新点放到错误位置甚至曲面外。统一走 3D 中点反投影。
            const BpxPoint3d guess(
                0.5 * (nodes[a].Point().X() + nodes[b].Point().X()),
                0.5 * (nodes[a].Point().Y() + nodes[b].Point().Y()),
                0.5 * (nodes[a].Point().Z() + nodes[b].Point().Z()));

            double midU = 0.0;
            double midV = 0.0;

            if (!surface.Project(guess, midU, midV))
                continue;

            const BpxPoint3d position = surface.Value(midU, midV);

            if (!m_Math.IsFinite(position))
                continue;

            const std::uint32_t id =
                static_cast<std::uint32_t>(data.Mesh.Nodes().size());

            data.Mesh.Nodes().push_back(BpxMeshNode(position));
            data.NodeUV.push_back(Point2d{midU, midV, id});

            midpoints[entry.first] = id;
        }

        if (midpoints.empty())
            break;

        SplitMarkedEdges(data, triStart, midpoints);
        changed = true;
    }

    return changed;
}

}  // namespace bpx::mesh

