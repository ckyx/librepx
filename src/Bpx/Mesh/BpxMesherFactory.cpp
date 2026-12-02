/**
 * @file BpxMesherFactory.cpp
 * @brief 曲面分类与网格器构造
 */
#include "BpxMesherFactory.h"

#include "BpxBandGridMesher.h"
#include "BpxFacetRefiner.h"
#include "BpxHoleMesher.h"
#include "BpxMeshDomain.h"
#include "BpxMesh.h"
#include "BpxTopologyOps.h"
#include "BpxPlanarMesher.h"
#include "BpxRuledMesher.h"
#include "BpxTpFace.h"

#include "BpxBezierSurface.h"
#include "BpxConeSurface.h"
#include "BpxCylinderSurface.h"
#include "BpxLinearSweepSurface.h"
#include "BpxNurbsSurface.h"
#include "BpxPlaneSurface.h"
#include "BpxRevolutionSurface.h"
#include "BpxSphereSurface.h"
#include "BpxTorusSurface.h"
#include "BpxNs.h"

namespace BpxNsMesh
{

const char* FaceSurfaceKindName(FaceSurfaceKind kind)
{
    switch (kind)
    {
    case FaceSurfaceKind::Plane:       return "PLANE";
    case FaceSurfaceKind::Cylinder:    return "CYLINDRICAL_SURFACE";
    case FaceSurfaceKind::Cone:        return "CONICAL_SURFACE";
    case FaceSurfaceKind::Sphere:      return "SPHERICAL_SURFACE";
    case FaceSurfaceKind::Torus:       return "TOROIDAL_SURFACE";
    case FaceSurfaceKind::Nurbs:       return "B_SPLINE_SURFACE_WITH_KNOTS";
    case FaceSurfaceKind::Bezier:      return "BEZIER_SURFACE";
    case FaceSurfaceKind::LinearSweep: return "SURFACE_OF_LINEAR_EXTRUSION";
    case FaceSurfaceKind::Revolution:  return "SURFACE_OF_REVOLUTION";
    case FaceSurfaceKind::Unknown:     return "UNKNOWN";
    }

    return "UNKNOWN";
}

FaceSurfaceKind BpxMesherFactory::Classify(const BpxSurface3d& surface,
                                               const SurfaceTraits& traits)
{
    // 几何上退化成平面的面按平面处理：STEP 里它们可能标成 NURBS/旋转面，
    // 但耳切是这类面唯一需要的方法（投影方格路径因此退出派发）。
    if (traits.planar)
        return FaceSurfaceKind::Plane;

    // 与 BpxSTEPMapping 建出的几何类一一对应。全部是 final 派生类，
    // 逐个 dynamic_cast 即可，没有继承歧义。
    if (dynamic_cast<const BpxPlaneSurface*>(&surface) != nullptr)
        return FaceSurfaceKind::Plane;
    if (dynamic_cast<const BpxCylinderSurface*>(&surface) != nullptr)
        return FaceSurfaceKind::Cylinder;
    if (dynamic_cast<const BpxConeSurface*>(&surface) != nullptr)
        return FaceSurfaceKind::Cone;
    if (dynamic_cast<const BpxSphereSurface*>(&surface) != nullptr)
        return FaceSurfaceKind::Sphere;
    if (dynamic_cast<const BpxTorusSurface*>(&surface) != nullptr)
        return FaceSurfaceKind::Torus;
    if (dynamic_cast<const BpxNurbsSurface*>(&surface) != nullptr)
        return FaceSurfaceKind::Nurbs;
    if (dynamic_cast<const BpxBezierSurface*>(&surface) != nullptr)
        return FaceSurfaceKind::Bezier;
    if (dynamic_cast<const BpxLinearSweepSurface*>(&surface) != nullptr)
        return FaceSurfaceKind::LinearSweep;
    if (dynamic_cast<const BpxRevolutionSurface*>(&surface) != nullptr)
        return FaceSurfaceKind::Revolution;

    return FaceSurfaceKind::Unknown;
}

std::unique_ptr<BpxFaceMesher> BpxMesherFactory::Create(
    FaceSurfaceKind kind,
    std::size_t holeCount,
    const FaceMesherTools& tools)
{
    switch (kind)
    {
    case FaceSurfaceKind::Plane:
        if (holeCount == 0)
            return std::unique_ptr<BpxFaceMesher>(
                new BpxPlanarNoHoleMesher(tools.PlanarMesher));
        return std::unique_ptr<BpxFaceMesher>(
            new BpxPlanarWithHoleMesher(tools.PlanarMesher));

    case FaceSurfaceKind::Cylinder:
        if (holeCount == 0)
            return std::unique_ptr<BpxFaceMesher>(
                new BpxCylinderFaceMesher(tools.RuledMesher));
        return std::unique_ptr<BpxFaceMesher>(new BpxCylinderWithHoleMesher(
            tools.TopologyOps, tools.BandGridMesher, tools.HolePunchMesher));

    case FaceSurfaceKind::Cone:
        if (holeCount == 0)
            return std::unique_ptr<BpxFaceMesher>(
                new BpxConeFaceMesher(tools.RuledMesher));
        return std::unique_ptr<BpxFaceMesher>(new BpxConeWithHoleMesher(
            tools.TopologyOps, tools.BandGridMesher, tools.HolePunchMesher));

    case FaceSurfaceKind::Sphere:
        return std::unique_ptr<BpxFaceMesher>(new BpxSphereFaceMesher(
            tools.TopologyOps, tools.BandGridMesher, tools.HolePunchMesher));

    case FaceSurfaceKind::Torus:
        return std::unique_ptr<BpxFaceMesher>(new BpxTorusFaceMesher(
            tools.TopologyOps, tools.BandGridMesher, tools.HolePunchMesher));

    case FaceSurfaceKind::Nurbs:
    case FaceSurfaceKind::Bezier:
    case FaceSurfaceKind::LinearSweep:
    case FaceSurfaceKind::Revolution:
        return std::unique_ptr<BpxFaceMesher>(new BpxParametricFaceMesher(
            tools.TopologyOps, tools.BandGridMesher,
            tools.HolePunchMesher, tools.RuledMesher));

    case FaceSurfaceKind::Unknown:
        break;
    }

    return std::unique_ptr<BpxFaceMesher>();
}

std::unique_ptr<BpxFaceMesher> BpxMesherFactory::CreateDelaunayFallback(
    const FaceMesherTools& tools)
{
    return std::unique_ptr<BpxFaceMesher>(new BpxDelaunayFaceMesher(tools.FacetRefiner));
}

BpxPlanarFaceMesherBase::BpxPlanarFaceMesherBase(
    const BpxPlanarMesher& planarMesher) noexcept
    : m_PlanarMesher(planarMesher)
{
}

bool BpxPlanarFaceMesherBase::Build(const FaceMeshRequest& request) const
{
    // 耳切只有一份实现：差别只是"要不要把内环一起交进去"。无环类始终传空表，
    // 带环类把 [1..] 全部交给同一个 BuildPlanar。
    std::vector<BpxNsMeshDetail::RingData> holes;

    if (SolveWithHoles() && request.HoleCount() > 0)
        holes.assign(request.Rings.begin() + 1, request.Rings.end());

    if (m_PlanarMesher.BuildPlanar(request.Face,
                                   request.Surface,
                                   request.Outer(),
                                   holes,
                                   request.Data,
                                   request.Options.LinearDeflection,
                                   request.Status))
    {
        m_Path = m_PlanarMesher.LastPath();
        return true;
    }

    // 边界点根本不在这张平面上（面坏，不是算法选错）：原样上报，别再兜底。
    if (request.Status == BpxMeshStatus::PlaneDeviation)
        return false;

    // 同一份耳切换平面度量坐标再切一次：STEP 的平面 UV 可能严重畸变（斜轴、
    // 超大比例），UV 里带孔桥接会失败；投影到平面基后边界点、顺序、共享关系
    // 一个不动，只是换了二维坐标。
    const bool built = m_PlanarMesher.BuildPlanarProjectedMesh(
        request.Face, request.Surface, request.Rings, request.Data,
        request.Options.LinearDeflection, request.Status);

    if (!built && std::getenv("BPX_MESH_TRACE") != nullptr)
        std::fprintf(stderr, "[plane] id=%d status=%s holes=%zu\n",
                     request.Face.Id(), BpxMeshStatusName(request.Status),
                     holes.size());

    return built;
}

BpxStripFaceMesherBase::BpxStripFaceMesherBase(
    const BpxRuledMesher& ruledMesher) noexcept
    : m_RuledMesher(ruledMesher)
{
}

bool BpxStripFaceMesherBase::Build(const FaceMeshRequest& request) const
{
    // 直纹带面：只取直向两端的两条弧链，弧到弧拉链成三角。straightU/straightV
    // 由面级能力描述子给出，柱面/锥面都是"直向 = v"，两弧链就是裁剪环的两条
    // 弧边。forceStrip 让直向只留一排三角——零曲率方向的单元数恒为 1。
    // 前提是环在参数域确实是"两条等参数弧 + 两条接缝"的矩形；被别的曲面切出
    // 任意边界（孔壁与外壳相交线、锥面被 NURBS 裁切）时，一条跨满直向的带
    // 会切进曲面里，弦高必爆，这时返回 false 交给 Delaunay。
    // BuildRuledStrip 的签名要求可写环（内部会清点成对重复的边节点）；这里
    // 的 Rings 是 BuildFaceMesh 的本地副本，不是只读输入。
    BpxNsMeshDetail::RingData& outer =
        const_cast<BpxNsMeshDetail::RingData&>(request.Rings.front());

    const double scale = std::max(BpxNsMeshDetail::RingScale(outer.UV), 1.0);

    return m_RuledMesher.BuildRuledStrip(request.Face,
                                         request.Surface,
                                         outer,
                                         request.Data,
                                         request.Traits.straightU,
                                         BpxNsMeshDetail::LengthEpsilon(scale),
                                         true);
}

BpxGridFaceMesherBase::BpxGridFaceMesherBase(
    const BpxTopologyOps& topologyOps,
    const BpxBandGridMesher& bandGridMesher,
    const BpxHolePunchMesher& holePunchMesher) noexcept
    : m_TopologyOps(topologyOps)
    , m_BandGridMesher(bandGridMesher)
    , m_HolePunchMesher(holePunchMesher)
{
}

bool BpxGridFaceMesherBase::BuildBandGrid(const FaceMeshRequest& request) const
{
    return m_BandGridMesher.BuildBandGrid(request.Face,
                                                    request.Surface,
                                                    request.Outer(),
                                                    request.Data,
                                                    request.Options,
                                                    request.Status);
}

BpxParametricFaceMesher::BpxParametricFaceMesher(
    const BpxTopologyOps& topologyOps,
    const BpxBandGridMesher& bandGridMesher,
    const BpxHolePunchMesher& holePunchMesher,
    const BpxRuledMesher& ruledMesher) noexcept
    : BpxGridFaceMesherBase(topologyOps, bandGridMesher, holePunchMesher)
    , m_RuledMesher(ruledMesher)
{
}

bool BpxParametricFaceMesher::Build(const FaceMeshRequest& request) const
{
    // 一个方向曲率恒为 0 的参数曲面（线性拉伸面、可展的 NURBS/Bezier、上端
    // 曲线环配下端标准圆的孔壁）本质上就是"两条弧链 + 两条接缝"的带面，按
    // 直纹带出网比铺方格更贴：零曲率方向只留一排三角。判不成带面时
    // BuildRuledStrip 自己回滚，这里再落回参数域方格，不影响后续路径。
    if (request.HoleCount() == 0 &&
        (request.Traits.straightU || request.Traits.straightV))
    {
        BpxNsMeshDetail::RingData& outer =
            const_cast<BpxNsMeshDetail::RingData&>(request.Rings.front());

        const double scale = std::max(BpxNsMeshDetail::RingScale(outer.UV), 1.0);

        if (m_RuledMesher.BuildRuledStrip(request.Face,
                                          request.Surface,
                                          outer,
                                          request.Data,
                                          request.Traits.straightU,
                                          BpxNsMeshDetail::LengthEpsilon(scale),
                                          true))
        {
            m_Path = "parametric-strip";
            return true;
        }
    }

    return BpxGridFaceMesherBase::Build(request);
}

bool BpxGridFaceMesherBase::Build(const FaceMeshRequest& request) const
{
    // 无内环的参数曲面先走"背景方格 + 边界裁剪"：方格铺满参数域，边界外的格子
    // 裁掉，比四边域判定宽容；裁不上再退回四边域结构化方格。
    if (request.HoleCount() == 0 && AllowBoundaryClip() && BuildBandGrid(request))
        return true;

    const std::size_t triMark = request.Data.Mesh.Triangles().size();

    if (!m_TopologyOps.BuildStructuredGrid(request.Face,
                                           request.Surface,
                                           request.Outer(),
                                           request.Data,
                                           request.DomainEps,
                                           request.Options))
        return false;

    if (request.HoleCount() == 0)
        return true;

    // 带内环：在已铺好的方格上挖孔，孔周格子改成向孔环站点收敛的扇形。
    // 失败不做局部补救——回滚由调用方按快照完成，整面换 Delaunay。
    std::vector<BpxNsMeshDetail::RingData> holes(request.Rings.begin() + 1,
                                        request.Rings.end());

    return m_HolePunchMesher.PunchHolesIntoGridMesh(request.Face,
                                                    request.Surface,
                                                    request.Outer(),
                                                    holes,
                                                    triMark,
                                                    request.Data);
}

BpxDelaunayFaceMesher::BpxDelaunayFaceMesher(
    const BpxFacetRefiner& facetRefiner) noexcept
    : m_FacetRefiner(facetRefiner)
{
}

bool BpxDelaunayFaceMesher::Build(const FaceMeshRequest& request) const
{
    return m_FacetRefiner.RefineTrimmedFacets(request.Surface,
                                              request.Rings,
                                              request.Face,
                                              request.Data,
                                              request.Data.Mesh.Triangles().size(),
                                              request.Options,
                                              request.Status);
}
}  // namespace BpxNsMesh

