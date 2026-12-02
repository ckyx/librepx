/**
 * @file BpxFaceMesher.h
 * @brief 单面网格化的对外接口：选项、入口、曲面能力判定、分类网格器契约
 *
 * 旧做法是十几条生成路径并列竞争、谁分数高谁上，面上到底用哪种方法取决于
 * 评分而不是面型。这里翻成"按 STEP 曲面类型分类，一类只走一种方法"：每个
 * 具体类只认一种曲面类型/拓扑，前提不成立就返回 false，由工厂换成 Delaunay
 * 兜底，不再横向比较。候选派发与评分已随之删除。
 *
 * 实现见 BpxFaceMesher.cpp（入口与曲面能力判定）、BpxMesherFactory.cpp
 * （分类与类名）。
 */
#ifndef BPX_FACE_MESHER_H_INCLUDED
#define BPX_FACE_MESHER_H_INCLUDED

#include "BpxMesh.h"

#include <cstddef>
#include <string>
#include <unordered_set>
#include <vector>
#include "BpxNs.h"

namespace BpxNsGeometry { class BpxSurface3d; }
namespace BpxNsTopology { class BpxTpEdge; }
namespace BpxNsTopology { class BpxTpFace; }
namespace BpxNsMesh
{

class BpxEdgeSampler;

struct BpxMeshOptions
{
    double LinearDeflection = 0.1;
    double AngularDeflection = 0.5;
    int SegmentsPerEdge = 16;

    /// 曲率自适应四叉树的最大细分级数（0 表示不细化；内部上限 8）
    int MaxRefinementLevel = 3;
    /// 单面三角形硬上限；0 表示不限制。达到上限后停止插点，保留已生成部分
    std::size_t MaxTriangles = 200000;
    /// 允许的最短三角形边长；0 表示不限制
    double MinEdgeLength = 0.0;
    /// 是否允许在裁剪环的直边上单面插入边界点。壳网格必须关闭，否则
    /// 相邻面拿到不同分段数，出现 T-junction；单面网格可以开启以恢复
    /// 直边附近的三角形密度。
    bool AllowBoundaryRefine = true;

    /// 网格纵横比口径（原 BPX_GRID_ASPECT）：行列网格在两个参数方向的
    /// 格数比上限
    double GridAspect = 4.0;

    /// 目标元件边长（整件口径）。>0 时行列网格与加密都按它排布，跨面密度
    /// 才一致；0 表示按面尺度自适应（6% 面包围盒对角线），仅在没有整件
    /// 尺度可用时退到这个口径。
    double TargetEdgeLength = 0.0;

    /// 面内格网的站点间距上限（本面口径，由边界环实际采出的中位站距给出）。
    /// 边界按弦高容差往往比整件目标边长细得多，格线如果比边界站距粗，就永远
    /// 穿不过边界站点，缝合列（母线、孔周）只能靠拉链硬接。0 表示不设，
    /// 等价于 TargetEdgeLength。
    double GridStationLength = 0.0;

    /// 允许按元件尺寸加密采样密度的边（只有壳网格会填）。裁剪环上的长直边
    /// 如果只有两个端点，孔/缝两侧的点相距上百毫米，Delaunay 只能连出细长条；
    /// 让这些边按"整件格距"分段，孔周才能排成格子。必须是两侧面都非平面
    /// 的边——平面上加密会破坏"矩形面两三角"的既有契约。
    const std::unordered_set<const BpxTpEdge*>* EdgeRefineSet = nullptr;
    /// 上述加密的目标段长（0 表示不加密）
    double EdgeSegmentLength = 0.0;

    /// 收尾顶点收缩轮数；0 表示关闭（原 BPX_NO_COLLAPSE）
    int CollapsePasses = 3;
};

/**
 * @brief 一张面网格化的耗时分解（秒）
 *
 * 六段对应流水线的六个阶段：环采样 → 分类网格器出网 → 环边界修复 →
 * 内部优化 → 细化/针状清理 → 收尾。失败的面同样填：只累加已走过的阶段，
 * 因此 Sum() 可能小于 Total。
 */
struct BpxMeshTiming
{
    double Ring = 0.0;      ///< 环采样与边加密
    double Factory = 0.0;   ///< 分类网格器出网（含 Delaunay 兜底）
    double Repair = 0.0;    ///< 环边界修复
    double Smooth = 0.0;    ///< 内部顶点优化
    double Refine = 0.0;    ///< 细化与针状三角清理
    double Finalize = 0.0;  ///< 去重/定向/法向/边界统计
    double Total = 0.0;     ///< 整面耗时（从入口到最后一个阶段）

    /// 六段之和；失败面可能小于 Total
    double Sum() const
    {
        return Ring + Factory + Repair + Smooth + Refine + Finalize;
    }
};

/// 面内格网该用的站点间距：本面边界站距优先，没设就退回整件目标边长
inline double GridStationLengthOf(const BpxMeshOptions& options)
{
    return options.GridStationLength > 0.0 ? options.GridStationLength
                                           : options.TargetEdgeLength;
}

/// 网格化一张面；不修改拓扑。失败时返回带状态的空网格
/// @param timing 非空时写入本面六段耗时（调用方负责清零/复用）
BpxMesh BuildFaceMesh(const BpxTpFace& face,
                      const BpxMeshOptions& options,
                      BpxEdgeSampler& sampler,
                      BpxMeshTiming* timing = nullptr);

/// 一个面网格化所需的曲面能力
struct SurfaceTraits
{
    bool planar = false;
    bool periodicU = false;
    bool periodicV = false;
    bool straightU = false;
    bool straightV = false;
    bool developable = false;
};

/// 曲面网格能力判定：参数方向是否直线族、曲面是否可展（高斯曲率 ≈ 0）
class BpxTraitsAnalyzer
{
public:
    BpxTraitsAnalyzer() noexcept {}

    bool IsParameterDirectionStraight(const BpxSurface3d& surface,
                                      double u0, double u1,
                                      double v0, double v1,
                                      double modelScale,
                                      bool& straightU,
                                      bool& straightV) const;

    bool IsDevelopableSurface(const BpxSurface3d& surface,
                              double u0, double u1,
                              double v0, double v1,
                              double modelScale) const;

    SurfaceTraits Analyze(const BpxSurface3d& surface,
                          double u0, double u1,
                          double v0, double v1,
                          double modelScale) const;
};

/// 曲面类型：与 BpxSTEPMapping 建出的几何类一一对应（STEP 实体名见注释）
enum class FaceSurfaceKind
{
    Plane,        ///< PLANE
    Cylinder,     ///< CYLINDRICAL_SURFACE
    Cone,         ///< CONICAL_SURFACE
    Sphere,       ///< SPHERICAL_SURFACE
    Torus,        ///< TOROIDAL_SURFACE
    Nurbs,        ///< B_SPLINE_SURFACE_WITH_KNOTS
    Bezier,       ///< BEZIER_SURFACE
    LinearSweep,  ///< SURFACE_OF_LINEAR_EXTRUSION
    Revolution,   ///< SURFACE_OF_REVOLUTION
    Unknown       ///< 没有对应实体的面：只能 Delaunay 兜底
};

const char* FaceSurfaceKindName(FaceSurfaceKind kind);

/// 一次面网格化的输入（只借不拥有；环/网格/状态的写入走 Data/Status）
struct FaceMeshRequest
{
    const BpxTpFace& Face;
    const BpxSurface3d& Surface;
    /// [0] 是外环，其余是内环；顺序与 BpxFaceMeshBuilder 里一致
    const std::vector<BpxNsMeshDetail::RingData>& Rings;
    BpxNsMeshDetail::FaceData& Data;
    const BpxMeshOptions& Options;
    const SurfaceTraits& Traits;
    BpxMeshStatus& Status;
    /// 参数空间结构判定容差（1e-6·面包围盒尺度）
    double DomainEps = 1e-9;

    const BpxNsMeshDetail::RingData& Outer() const { return Rings.front(); }
    std::size_t HoleCount() const { return Rings.size() - 1; }
};

/**
 * @brief 分类网格器接口
 *
 * 约定：Build() 只在"这张面就是自己这一类"时返回 true；拓扑前提不成立、缝合
 * 不上、超三角预算一律返回 false，由调用方换 Delaunay。不允许"尽力而为"地
 * 拼半张网，否则后面的验收只能整面丢弃。
 */
class BpxFaceMesher
{
public:
    virtual ~BpxFaceMesher() = default;

    /// 路径名（写进 trace 与 usedPath）
    virtual const char* Name() const = 0;

    /// 出网；成功返回 true 并追加到 Data.Mesh
    virtual bool Build(const FaceMeshRequest& request) const = 0;

    /// 是否为结构网格（行列/条带直接排布）：这类不做内部 Laplacian 抛光
    virtual bool Structural() const { return true; }
};

}  // namespace BpxNsMesh
#endif  // BPX_FACE_MESHER_H_INCLUDED
