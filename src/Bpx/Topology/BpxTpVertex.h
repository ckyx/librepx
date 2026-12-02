/**
 * @file    BpxTpVertex.h
 * @brief   拓扑顶点（BREP 中的 0 维实体）
 * @ingroup Topology
 *
 * @details
 *   BpxTpVertex 把一个空间位置（BpxPoint3d）包装为拓扑实体，是 BpxTpEdge 的端点。
 *   几何与拓扑在这里刻意分离：顶点只回答「我在哪」，边才回答「我怎么连」。
 *
 * @par 所有权
 *   顶点按值拷贝位置数据；在 BpxTpEdge 中顶点以**非拥有指针**引用，生命周期由
 *   上层拓扑模型（后续的 Body/Shell 容器）统一管理，因此顶点对象地址必须稳定。
 *
 * @par 标识（BpxVertexId）
 *   顶点标识用于拓扑模型的去重/索引。当前构造不接收标识，m_Id 初始化为 0
 *   表示「尚未分配」；标识分配策略（全局递增或由模型指派）待拓扑容器落地后
 *   统一实现，在此之前不要依赖 Id 的唯一性。
 *
 * @par 线程安全与异常
 *   构造后不可变，读访问可并发；构造与析构不抛异常。
 */
#ifndef BPX_TOPOLOGY_VERTEX_H_INCLUDED
#define BPX_TOPOLOGY_VERTEX_H_INCLUDED

#include "BpxCore.h"
#include "BpxPoint3d.h"
#include "BpxTolerance.h"
#include "BpxTpShape.h"
#include "BpxNs.h"

namespace BpxNsTopology
{

/** @brief 顶点标识类型（BpxId 的别名，保留旧名以兼容既有调用） */
using BpxVertexId = BpxId;

/**
 * @note 顶点是 BpxTpShape 的派生实体（BpxShapeType::Vertex）。点没有方向，
 *       因此 Orientation() 恒为 Forward，Reverse() 为空操作。
 */
class BpxTpVertex : public BpxTpShape
{
public:
    /**
     * @brief 以空间位置构造顶点（标识保持 0，表示「尚未分配」）
     * @param point      顶点位置（mm），按值持有
     * @param graphToken 所属图令牌；默认 0 表示直接构造、不归属任何图
     */
    explicit BpxTpVertex(
        const BpxPoint3d& point,
        BpxGraphToken graphToken = 0,
        BpxTolerance tolerance = BpxDefaultTolerance());

    /**
     * @brief 以位置与标识构造顶点
     * @param id         拓扑标识，由 BpxTpStorage 指派；0 表示未分配
     * @param point      顶点位置（mm），按值持有
     * @param graphToken 所属图令牌，由 BpxTpStorage 传入；默认 0 表示直接构造
     * @note  直接指定标识供拓扑容器使用，外部代码应通过 BpxTpStorage::CreateVertex
     *        创建顶点，避免出现手工编号与仓储编号冲突。
     */
    BpxTpVertex(
        BpxId id,
        const BpxPoint3d& point,
        BpxGraphToken graphToken = 0,
        BpxTolerance tolerance = BpxDefaultTolerance());

    /** @brief 析构（值类型） */
    ~BpxTpVertex();

    /**
     * @brief  取顶点位置
     * @return 位置的**值拷贝**；修改返回值不会影响顶点自身
     */
    BpxPoint3d Point() const;

    /**
     * @brief  取拓扑标识
     * @return 标识；0 表示该顶点尚未被拓扑模型收录（此时 IsNull() 为真）
     */
    BpxId Id() const noexcept;

    /**
     * @brief 方向翻转（空操作）
     * @details 0 维实体没有走向，基类的方向标记对顶点不适用，故保持 Forward。
     */
    void Reverse() override;

    /**
     * @brief 两个顶点在给定容差内是否重合
     * @param other     另一个顶点
     * @param tolerance 线性容差（mm）
     * @return 两点欧氏距离不超过 tolerance 时返回 true
     * @note  只比较位置，不比较标识；用于线框连通性/闭合性检查。
     *        tolerance <= 0 时按严格相等（距离恰为 0）处理。
     */
    bool IsCoincident(
        const BpxTpVertex& other,
        double tolerance) const noexcept;

private:
    BpxPoint3d m_Point; ///< 顶点位置（mm）
};

}  // namespace BpxNsTopology
#endif // BPX_TOPOLOGY_VERTEX_H_INCLUDED
