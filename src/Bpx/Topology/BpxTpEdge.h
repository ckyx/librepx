/**
 * @file    BpxTpEdge.h
 * @brief   拓扑边（BREP 中的 1 维实体：一段有向曲线段）
 * @ingroup Topology
 *
 * @details
 *   BpxTpEdge 把「几何曲线」与「拓扑端点」绑定在一起：
 *   - 几何：一条 BpxCurve3d 曲线，以及它在曲线参数域上的区间 [FirstPm, LastPm]；
 *   - 拓扑：起点/终点两个 BpxTpVertex，以及一个方向标记 BpxOrientation。
 *
 *   参数化关系（Forward 方向）：
 *   @f[ StartPoint = Curve(FirstPm),\quad EndPoint = Curve(LastPm) @f]
 *   Reversed 方向则把两者对调：几何不变，拓扑走向相反。这样同一条几何曲线可以在
 *   不同边中被不同方向复用，符合 BREP 的 half-edge/共享边语义。
 *
 * @par 构造期不变式（违反即抛 std::invalid_argument）
 *   1. Id 非 0（0 保留给「未分配」）；
 *   2. 参数区间有限且 FirstPm < LastPm（闭区间不许退化为点，也不许反向）；
 *   3. linearTolerance 有限且 > 0；
 *   4. 曲线两端点与拓扑顶点一致，误差不超过 linearTolerance
 *      （Forward: 首↔Start、尾↔End；Reversed: 首↔End、尾↔Start）。
 *
 * @par 所有权与生命周期（全部为非拥有引用）
 *   - 曲线：只保存 `const BpxCurve3d*`，由上层几何仓库（如 BpxTpStorage）或调用方
 *     负责销毁，曲线在边存活期间必须有效且地址稳定；
 *   - 顶点：非拥有指针，由上层拓扑存储统一管理，地址同样必须稳定。
 *   本类不含任何 std::unique_ptr 成员，因此同一条曲线可被多条边共享。
 *
 * @par 复制语义
 *   禁用拷贝与移动：边的「身份」（Id + 引用关系）不可复制，拷贝会制造两个指向
 *   同一顶点的身份对象，破坏拓扑一致性。
 *
 * @par 线程安全
 *   构造完成后全部访问器为 const（不修改任何成员），可并发读取；本类不是线程安全
 *   的容器元素，跨线程共享时应由上层做同步。
 */
#ifndef BPX_TOPOLOGY_EDGE_H_INCLUDED
#define BPX_TOPOLOGY_EDGE_H_INCLUDED

#include "BpxCore.h"
#include "BpxCurve3d.h"
#include "BpxPoint3d.h"
#include "BpxTpShape.h"
#include "BpxHandle.h"
#include "BpxTpVertex.h"
#include "BpxNs.h"

namespace BpxNsTopology
{

/** @brief 边的拓扑标识类型（BpxId 的别名，保留旧名以兼容既有调用） */
using BpxEdgeId = BpxId;

/**
 * @brief 边的拓扑方向（BpxOrientation 的别名，保留旧名以兼容既有调用）
 * @details
 *   Forward  ：拓扑起点对应曲线 FirstPm，终点对应 LastPm；
 *   Reversed ：拓扑起点对应曲线 LastPm，终点对应 FirstPm。
 */
using BpxEdgeOrientation = BpxOrientation;

/**
 * @note 边是 BpxTpShape 的派生实体（BpxShapeType::Edge），标识与方向统一由基类持有；
 *       Reverse() 在翻标记的同时交换两端顶点，保证 StartVertex/StartPoint 始终自洽。
 */
class BpxTpEdge final : public BpxTpShape
{
public:
    /**
     * @brief 构造一条边
     * @param id              边标识（非 0）
     * @param curve           几何曲线（非拥有引用，须在边生命周期内有效且地址稳定）
     * @param startVertex     拓扑起点顶点（非拥有引用，须在边生命周期内有效）
     * @param endVertex       拓扑终点顶点（同上）
     * @param firstParameter  曲线参数区间下界（有限）
     * @param lastParameter   曲线参数区间上界（有限且 > firstParameter）
     * @param orientation     拓扑方向
     * @param linearTolerance 线性容差（> 0，单位 mm），用于端点一致性校验
     * @param graphToken      所属图令牌；0 表示直接构造、不归属任何图
     * @throw std::invalid_argument 任一不变式被违反
     */
    BpxTpEdge(BpxId id,
            BpxHandle<BpxCurve3d> curve,
            BpxHandle<BpxTpVertex> startVertex,
            BpxHandle<BpxTpVertex> endVertex,
            double firstParameter,
            double lastParameter,
            BpxOrientation orientation,
            double linearTolerance,
            BpxGraphToken graphToken = 0);

    /// 借用曲线/顶点（不拥有；调用方保证生命周期覆盖本边）
    BpxTpEdge(BpxId id,
            const BpxCurve3d& curve,
            BpxTpVertex& startVertex,
            BpxTpVertex& endVertex,
            double firstParameter,
            double lastParameter,
            BpxOrientation orientation,
            double linearTolerance,
            BpxGraphToken graphToken = 0);

    // 禁止复制：身份与引用关系不可复制（见文件头「复制语义」）
    BpxTpEdge(const BpxTpEdge&) = delete;
    BpxTpEdge& operator=(const BpxTpEdge&) = delete;

    // 禁止移动：保持对象地址稳定，避免外部持有的指针失效
    BpxTpEdge(BpxTpEdge&&) = delete;
    BpxTpEdge& operator=(BpxTpEdge&&) = delete;

    /** @brief 析构：不释放任何外部对象（曲线与顶点均非拥有） */
    ~BpxTpEdge() = default;

    /** @return 边标识 */
    BpxId Id() const noexcept;

    /** @return 拓扑起点顶点（非拥有引用） */
    const BpxTpVertex& StartVertex() const noexcept;

    /** @return 拓扑终点顶点（非拥有引用） */
    const BpxTpVertex& EndVertex() const noexcept;

    /** @return 几何曲线（只读引用；生命周期由上层负责） */
    const BpxCurve3d& Curve() const noexcept;

    /** @return 曲线参数区间下界 */
    double FirstParameter() const noexcept;

    /** @return 曲线参数区间上界 */
    double LastParameter() const noexcept;

    /**
     * @brief 翻转拓扑方向
     * @details 几何曲线与参数区间保持不变，交换两端顶点后由基类翻转方向标记；
     *          翻转后 StartPoint/EndPoint 自动对调。
     */
    void Reverse() override;

    /** @return 线性容差（mm） */
    double LinearTolerance() const noexcept;

    /** @return 拓扑起点处的几何坐标（已按方向换算） */
    BpxPoint3d StartPoint() const;

    /** @return 拓扑终点处的几何坐标（已按方向换算） */
    BpxPoint3d EndPoint() const;

private:
    BpxHandle<BpxCurve3d> m_Curve;   ///< 持有几何曲线
    BpxHandle<BpxTpVertex> m_Start;  ///< 持有拓扑起点
    BpxHandle<BpxTpVertex> m_End;    ///< 持有拓扑终点
    double m_FirstPm;            ///< 曲线参数区间下界
    double m_LastPm;             ///< 曲线参数区间上界
};

}  // namespace BpxNsTopology
#endif // BPX_TOPOLOGY_EDGE_H_INCLUDED
