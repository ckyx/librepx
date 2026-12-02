/**
 * @file    BpxTpCompound.h
 * @brief   复合形状（BREP 中的 0 维容器实体：把若干形状打包成一个整体）
 * @ingroup Topology
 *
 * @details
 *   复合形状不携带几何，只按顺序引用若干**其他**形状（顶点、边、线框、面、壳、体，
 *   甚至嵌套的复合体），用于「把一组形状当成一个形状」参与选择、显示与导出。
 *
 * @par 所有权
 *   子形状以 BpxHandle 引用：由上层拓扑存储建立的关系持拥有句柄，借用句柄只登记引用、
 *   不参与计数。拥有句柄会让复合体保活其子形状；调用方仍需避免构造出互相引用的
 *   复合体环（环上的计数无法归零）。
 *
 * @par 方向语义
 *   Reverse() 只翻自身方向标记，不级联改写子形状的方向（子形状是共享的，级联翻转
 *   会破坏其他引用者看到的朝向）。
 */
#ifndef BPX_TOPOLOGY_COMPOUND_H_INCLUDED
#define BPX_TOPOLOGY_COMPOUND_H_INCLUDED

#include "BpxHandle.h"
#include "BpxTpShape.h"

#include <cstddef>
#include <vector>
#include "BpxNs.h"

namespace BpxNsTopology
{

/** @brief 复合体的拓扑标识类型（BpxId 的别名，保留旧名以兼容既有调用） */
using CompoundId = BpxId;

class BpxTpCompound final : public BpxTpShape
{
public:
    /**
     * @brief 构造一个空复合体
     * @param id         复合体标识（非 0）
     * @param graphToken 所属图令牌；0 表示直接构造、不归属任何图
     * @throw std::invalid_argument Id 为 0
     */
    explicit BpxTpCompound(BpxId id, BpxGraphToken graphToken = 0);

    BpxTpCompound(const BpxTpCompound&) = delete;
    BpxTpCompound& operator=(const BpxTpCompound&) = delete;
    BpxTpCompound(BpxTpCompound&&) = delete;
    BpxTpCompound& operator=(BpxTpCompound&&) = delete;

    ~BpxTpCompound() = default;

    BpxId Id() const noexcept;

    /**
     * @brief 追加一个子形状（持有句柄）
     * @param shape 子形状句柄（拥有引用；借用句柄只登记引用）
     * @throw std::invalid_argument 句柄为空、指向空形状（IsNull() 为真），或与本复合体同址
     * @note  不去重：同一个形状重复追加会重复出现在子形状列表里。
     */
    void AddShape(BpxHandle<BpxTpShape> shape);

    /**
     * @brief 追加一个子形状（借用）
     * @param shape 子形状（非拥有引用，须在本复合体存活期间有效且地址稳定）
     * @throw std::invalid_argument 子形状为空形状（IsNull() 为真）或与本复合体同址
     * @note  不去重：同一个形状重复追加会重复出现在子形状列表里。
     */
    void AddShape(const BpxTpShape& shape);

    /** @return 子形状句柄列表（只读） */
    const std::vector<BpxHandle<BpxTpShape>>& Shapes() const noexcept;

    /** @return 子形状数量 */
    std::size_t ShapeCount() const noexcept;

    /** @brief 取第 index 个子形状 @throw std::out_of_range 下标越界 */
    const BpxTpShape& GetShape(std::size_t index) const;

    /** @return 是否没有子形状 */
    bool IsEmpty() const noexcept;

    /**
     * @brief 翻转自身方向标记
     * @details 只翻基类标记；子形状的方向不改写（见文件头「方向语义」）。
     */
    void Reverse() override;

private:
    // 关系句柄：存储建立的关系持拥有句柄；借用句柄不参与计数。
    std::vector<BpxHandle<BpxTpShape>> m_Shapes;
};

}  // namespace BpxNsTopology
#endif // BPX_TOPOLOGY_COMPOUND_H_INCLUDED
