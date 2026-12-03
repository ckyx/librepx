#ifndef BPX_MODELING_MAKEPRIMARY_H_INCLUDED
#define BPX_MODELING_MAKEPRIMARY_H_INCLUDED

#include "BpxCurve3d.h"
#include "BpxHandle.h"
#include "BpxMakeShape.h"
#include "BpxPlaneSurface.h"
#include "BpxPoint3d.h"
#include "BpxShape.h"
#include "BpxTpGraph.h"
#include "BpxTypedShape.h"
#include "BpxVector3d.h"
#include "BpxNs.h"

#include <vector>

namespace BpxNsModeling
{

/**
 * @class BpxMakePrimary
 * @brief 点、线、环、面、复合体的原语构造器
 * @ingroup Modeling
 *
 * 自下而上：输入点、点列、曲线、线框或曲面，用 MakeAs<BpxVertex> /
 * MakeAs<BpxEdge> / MakeAs<BpxWire> / MakeAs<BpxFace> / MakeAs<BpxCompound>
 * 拿到具体类型。调用方不再接触 BpxTpStorage。
 *
 * 每个构造器自带一张图，所有产出都落在这张图里；用 Graph() 把图交给下一个
 * 构造器，就能在同一张图上共用顶点与直线边（圆角、倒角需要两条线框共用同一条棱）。
 * 同一张图内按容差去重：坐标相同的点复用同一个顶点，端点相同的直线复用同一条边。
 *
 * 输入与种类一一对应，MakeAs 的类型必须与输入匹配，否则返回 InvalidTopology：
 *   - 一个点 -> BpxVertex
 *   - 两个点 / 一条曲线 -> BpxEdge
 *   - 三个及以上点（闭合或开口点列）-> BpxWire
 *   - 线框（可带平面）-> BpxFace
 *   - 若干形状 -> BpxCompound
 *
 * 构造器本身不抛异常；输入不合法（点数不足、相邻点重合、跨图拼接、空线框等）
 * 在 MakeAs 时以 BpxStatus 返回。只有空图句柄、空线框这类"没有图可挂"的入参
 * 才抛 std::invalid_argument。
 */
class BpxMakePrimary final : public BpxMakeShape
{
public:
    /// 输入种类；决定 MakeAs 能产出什么
    enum class Input
    {
        Empty,
        Point,
        Segment,
        Polyline,
        Curve,
        Wire,
        Shapes
    };

    /// 自带一张新图的空构造器
    BpxMakePrimary();

    /// 自带一张新图，指定线性容差
    explicit BpxMakePrimary(double linearTolerance);

    /// 挂到已有图上（与其他构造器共享顶点、边）
    explicit BpxMakePrimary(const BpxHandle<BpxTpGraph>& graph);

    BpxMakePrimary(const BpxHandle<BpxTpGraph>& graph, double linearTolerance);

    /// 点
    explicit BpxMakePrimary(const BpxPoint3d& point);
    BpxMakePrimary(const BpxHandle<BpxTpGraph>& graph, const BpxPoint3d& point);

    /// 两点：一条直线边
    BpxMakePrimary(const BpxPoint3d& start, const BpxPoint3d& end);
    BpxMakePrimary(
        const BpxHandle<BpxTpGraph>& graph,
        const BpxPoint3d& start,
        const BpxPoint3d& end);

    /// 点列：两点出一条边，三点及以上出一条线框
    explicit BpxMakePrimary(
        const std::vector<BpxPoint3d>& points, bool closed = true);
    BpxMakePrimary(
        const BpxHandle<BpxTpGraph>& graph,
        const std::vector<BpxPoint3d>& points,
        bool closed = true);

    /// 曲线 + 参数区间：一条边
    BpxMakePrimary(
        const BpxHandle<BpxCurve3d>& curve,
        double firstParameter,
        double lastParameter);
    BpxMakePrimary(
        const BpxHandle<BpxTpGraph>& graph,
        const BpxHandle<BpxCurve3d>& curve,
        double firstParameter,
        double lastParameter);

    /// 线框：一张面，平面按线框绕向拟合（法向即绕向法向）
    explicit BpxMakePrimary(const BpxShape& wire);

    /// 线框 + 平面句柄：一张面
    BpxMakePrimary(
        const BpxShape& wire, const BpxHandle<BpxPlaneSurface>& plane);

    /// 线框 + 基点与 u/v 方向：一张面
    BpxMakePrimary(
        const BpxShape& wire,
        const BpxPoint3d& origin,
        const BpxVector3d& u,
        const BpxVector3d& v);

    /// 若干形状：一个复合体
    explicit BpxMakePrimary(const std::vector<BpxShape>& shapes);

    /// 本构造器的图
    const BpxHandle<BpxTpGraph>& Graph() const noexcept
    {
        return m_Graph;
    }

    /// 线性容差（mm）
    double LinearTolerance() const noexcept
    {
        return m_LinearTolerance;
    }

    /// 结果种类
    Input InputKind() const noexcept
    {
        return m_Input;
    }

    /// 强制构造并按 BpxShape 返回（遮蔽基类同名函数）
    BpxResult<BpxShape> Make() const noexcept;

    /// 强制构造并按 BpxShape 返回（遮蔽基类同名函数）
    BpxShape Shape() const noexcept;

    /**
     * @brief 按具体类型取结果
     * @tparam HandleType BpxVertex / BpxEdge / BpxWire / BpxFace / BpxCompound
     * @return 构造失败返回 BpxStatus；类型与输入不匹配返回 InvalidTopology
     * @note 结果缓存在构造器内，重复调用返回同一个实体，不会重复建点建边。
     */
    template <typename HandleType>
    BpxResult<HandleType> MakeAs() const noexcept
    {
        try
        {
            BpxResult<BpxShape> built =
                const_cast<BpxMakePrimary*>(this)->Build();

            if (!built.IsOk())
            {
                return BpxFail<HandleType>(built.Status());
            }

            return BpxOk(HandleType(built.Value()));
        }
        catch (...)
        {
            return BpxFail<HandleType>(BpxStatus::InvalidTopology);
        }
    }

private:
    BpxResult<BpxShape> Build();
    BpxResult<BpxShape> BuildVertex();
    BpxResult<BpxShape> BuildEdge();
    BpxResult<BpxShape> BuildWire();
    BpxResult<BpxShape> BuildFace();
    BpxResult<BpxShape> BuildCompound();

    void UseGraph(const BpxHandle<BpxTpGraph>& graph);
    void UseOwnGraph(double linearTolerance);

    BpxHandle<BpxTpGraph> m_Graph;
    BpxTpStorage* m_Storage = nullptr;
    double m_LinearTolerance = 0.0;

    Input m_Input = Input::Empty;

    BpxPoint3d m_Start{0.0, 0.0, 0.0};
    BpxPoint3d m_End{0.0, 0.0, 0.0};

    std::vector<BpxPoint3d> m_Points;
    bool m_Closed = true;

    BpxHandle<BpxCurve3d> m_Curve;
    double m_FirstParameter = 0.0;
    double m_LastParameter = 0.0;

    BpxShape m_Wire;
    BpxHandle<BpxPlaneSurface> m_Plane;

    std::vector<BpxShape> m_Shapes;
};

}  // namespace BpxNsModeling
#endif  // BPX_MODELING_MAKEPRIMARY_H_INCLUDED
