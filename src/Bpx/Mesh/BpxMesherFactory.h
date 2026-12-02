/**
 * @file BpxMesherFactory.h
 * @brief 面网格工厂：按 STEP 曲面类型 + 是否有内环，构造唯一一个分类网格器
 *
 * 派发规则的唯一入口。BuildFaceMesh 不再自己排 Try 列表，只问工厂两件事：
 * 这张面属于哪一类（Classify），这一类该用哪个类出网（Create）。
 * 未命中的类型一律 Delaunay（CreateDelaunayFallback）。
 */
#ifndef BPX_MESHER_FACTORY_H_INCLUDED
#define BPX_MESHER_FACTORY_H_INCLUDED

#include "BpxFaceMesher.h"

#include <cstddef>
#include <memory>
#include "BpxNs.h"

namespace BpxNsGeometry { class BpxSurface3d; }
namespace BpxNsMesh
{

class BpxPlanarMesher;
class BpxRuledMesher;
class BpxBandGridMesher;
class BpxHolePunchMesher;
class BpxTopologyOps;
class BpxFacetRefiner;

/**
 * @brief 平面族基类：耳切法
 *
 * 平面无论有没有内环都用耳切，只有"连不连内环"的区别。算法只有一份：
 * BuildPlanar 本身就是"裁剪环耳切 + 内环"，两个派生类只是转达一个布尔。
 */
class BpxPlanarFaceMesherBase : public BpxFaceMesher
{
public:
    explicit BpxPlanarFaceMesherBase(const BpxPlanarMesher& planarMesher) noexcept;

    bool Build(const FaceMeshRequest& request) const override;
    const char* Name() const override { return m_Path; }

protected:
    /// 是否把内环一起交给耳切
    virtual bool SolveWithHoles() const = 0;

    mutable const char* m_Path = "planar-earclip";

private:
    const BpxPlanarMesher& m_PlanarMesher;
};

/// 平面 · 无内环
class BpxPlanarNoHoleMesher final : public BpxPlanarFaceMesherBase
{
public:
    explicit BpxPlanarNoHoleMesher(const BpxPlanarMesher& planarMesher) noexcept
        : BpxPlanarFaceMesherBase(planarMesher)
    {
    }

protected:
    bool SolveWithHoles() const override { return false; }
};

/// 平面 · 带内环
class BpxPlanarWithHoleMesher final : public BpxPlanarFaceMesherBase
{
public:
    explicit BpxPlanarWithHoleMesher(const BpxPlanarMesher& planarMesher) noexcept
        : BpxPlanarFaceMesherBase(planarMesher)
    {
        m_Path = "planar-earclip-holes";
    }

protected:
    bool SolveWithHoles() const override { return true; }
};

/**
 * @brief 弧链耳切族基类：柱面/锥面（无内环）
 *
 * 柱面与锥面都是"两条弧链 + 两条接缝"的带面：直母线方向只有两条弧，弧到弧
 * 之间做耳切，每个三角跨越整个直向跨度，直向单元数恒为 1（零曲率方向不插
 * 格）。环被别的曲面切成任意边界时（孔壁与外壳的交线、锥面被 NURBS 裁切），
 * 一行跨满直向的带会切进曲面里，这时返回 false，交给 Delaunay。
 */
class BpxStripFaceMesherBase : public BpxFaceMesher
{
public:
    explicit BpxStripFaceMesherBase(const BpxRuledMesher& ruledMesher) noexcept;

    bool Build(const FaceMeshRequest& request) const override;

private:
    const BpxRuledMesher& m_RuledMesher;
};

/// 柱面 · 无内环：u 向耳切
class BpxCylinderFaceMesher final : public BpxStripFaceMesherBase
{
public:
    using BpxStripFaceMesherBase::BpxStripFaceMesherBase;
    const char* Name() const override { return "cylinder-ustrip"; }
};

/// 锥面 · 无内环：u 向耳切
class BpxConeFaceMesher final : public BpxStripFaceMesherBase
{
public:
    using BpxStripFaceMesherBase::BpxStripFaceMesherBase;
    const char* Name() const override { return "cone-ustrip"; }
};

/**
 * @brief 参数网格族基类：参数域方格（图1 形态）
 *
 * 背景方格铺满参数域，外环之外裁掉；有内环时在既有方格上挖孔，孔周格子改成
 * 向孔环站点收敛的扇形——这正是参考图里"方格 + 孔周放射"的结构。
 * 球面/圆环面/参数曲面/带孔柱面锥面都归这一族，差别只在 Name。
 */
class BpxGridFaceMesherBase : public BpxFaceMesher
{
public:
    BpxGridFaceMesherBase(const BpxTopologyOps& topologyOps,
                          const BpxBandGridMesher& bandGridMesher,
                          const BpxHolePunchMesher& holePunchMesher) noexcept;

    bool Build(const FaceMeshRequest& request) const override;

protected:
    /// 无内环时是否先试"背景方格 + 边界裁剪"（参数曲面更宽，球/环面不需要）
    virtual bool AllowBoundaryClip() const { return false; }

private:
    bool BuildBandGrid(const FaceMeshRequest& request) const;

    const BpxTopologyOps& m_TopologyOps;
    const BpxBandGridMesher& m_BandGridMesher;
    const BpxHolePunchMesher& m_HolePunchMesher;
};

/// 参数曲面（NURBS / Bezier / 线性拉伸 / 旋转面）
class BpxParametricFaceMesher final : public BpxGridFaceMesherBase
{
public:
    BpxParametricFaceMesher(const BpxTopologyOps& topologyOps,
                            const BpxBandGridMesher& bandGridMesher,
                            const BpxHolePunchMesher& holePunchMesher,
                            const BpxRuledMesher& ruledMesher) noexcept;

    const char* Name() const override { return m_Path; }

    /**
     * @brief 先试直纹带，再落参数域方格
     *
     * 不是标准柱面、但有一个方向曲率恒为 0 的曲面（拉伸面、可展的 NURBS/
     * Bezier、上端曲线环下端标准圆的孔壁）同样是"两条弧链 + 两条接缝"，
     * 可以直接按直纹带出网，零曲率方向只留一排三角。无内环且方向判定成立时
     * 先试 BuildRuledStrip：它在判不成立时自己回滚（节点/三角形/UV 复位），
     * 失败再落到参数域方格，不影响后续路径。
     */
    bool Build(const FaceMeshRequest& request) const override;

protected:
    bool AllowBoundaryClip() const override { return true; }

private:
    const BpxRuledMesher& m_RuledMesher;
    /// 实际走的路径：试成直纹带写 "parametric-strip"，否则 "parametric-grid"
    mutable const char* m_Path = "parametric-grid";
};

/// 球面
class BpxSphereFaceMesher final : public BpxGridFaceMesherBase
{
public:
    using BpxGridFaceMesherBase::BpxGridFaceMesherBase;
    const char* Name() const override { return "spherical-grid"; }
};

/// 圆环面
class BpxTorusFaceMesher final : public BpxGridFaceMesherBase
{
public:
    using BpxGridFaceMesherBase::BpxGridFaceMesherBase;
    const char* Name() const override { return "toroidal-grid"; }
};

/// 柱面 · 带内环
class BpxCylinderWithHoleMesher final : public BpxGridFaceMesherBase
{
public:
    using BpxGridFaceMesherBase::BpxGridFaceMesherBase;
    const char* Name() const override { return "cylinder-hole-grid"; }
};

/// 锥面 · 带内环
class BpxConeWithHoleMesher final : public BpxGridFaceMesherBase
{
public:
    using BpxGridFaceMesherBase::BpxGridFaceMesherBase;
    const char* Name() const override { return "cone-hole-grid"; }
};

/**
 * @brief 兜底：参数域约束 Delaunay
 *
 * 上面所有分类都不适用（或该类自己失败）时的唯一退路：参数域约束 Delaunay
 * + 最长边二分。它不认面型，任何裁剪形态都能出网。
 */
class BpxDelaunayFaceMesher final : public BpxFaceMesher
{
public:
    explicit BpxDelaunayFaceMesher(const BpxFacetRefiner& facetRefiner) noexcept;

    const char* Name() const override { return "delaunay"; }
    bool Build(const FaceMeshRequest& request) const override;
    bool Structural() const override { return false; }

private:
    const BpxFacetRefiner& m_FacetRefiner;
};

class BpxTopologyOps;
class BpxPlanarMesher;
class BpxRuledMesher;
class BpxBandGridMesher;
class BpxHolePunchMesher;
class BpxFacetRefiner;

/// 工厂构造网格器时借用的已有网格器（全部由 BpxFaceMeshBuilder 持有）
struct FaceMesherTools
{
    const BpxTopologyOps& TopologyOps;
    const BpxPlanarMesher& PlanarMesher;
    const BpxRuledMesher& RuledMesher;
    const BpxBandGridMesher& BandGridMesher;
    const BpxHolePunchMesher& HolePunchMesher;
    const BpxFacetRefiner& FacetRefiner;
};

class BpxMesherFactory
{
public:
    /**
     * @brief 判定曲面类型
     * @note 几何上退化成平面的面（traits.planar）一律按平面处理：耳切是这类面
     *       唯一需要的方法，投影方格路径因此退出派发。
     */
    static FaceSurfaceKind Classify(const BpxSurface3d& surface,
                                    const SurfaceTraits& traits);

    /**
     * @brief 按类型与孔数构造网格器
     * @param holeCount 内环数量（0 表示无孔）
     * @return 没有对应类时返回 nullptr，调用方改用 Delaunay 兜底
     */
    static std::unique_ptr<BpxFaceMesher> Create(FaceSurfaceKind kind,
                                                 std::size_t holeCount,
                                                 const FaceMesherTools& tools);

    /// Delaunay 兜底（分类未命中或分类网格器自己失败时使用）
    static std::unique_ptr<BpxFaceMesher> CreateDelaunayFallback(
        const FaceMesherTools& tools);
};

}  // namespace BpxNsMesh
#endif  // BPX_MESHER_FACTORY_H_INCLUDED
