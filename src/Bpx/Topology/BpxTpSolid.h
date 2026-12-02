#ifndef __BpxSolid_H__
#define __BpxSolid_H__

#include "BpxCore.h"
#include "BpxHandle.h"
#include "BpxTpShape.h"
#include "BpxTpShell.h"

#include <cstddef>
#include <stdexcept>
#include <vector>
#include "BpxNs.h"

namespace BpxNsTopology
{

/** @brief 体的拓扑标识类型（BpxId 的别名，保留旧名以兼容既有调用） */
using SolidId = BpxId;

/**
 * @note 体是 BpxTpShape 的派生实体（BpxShapeType::Solid）。它以句柄引用外壳与内壳：
 *       由上层拓扑存储建立的关系持拥有句柄，借用句柄只登记引用、不参与计数。
 *       Reverse() 只翻自身方向标记，内部壳与面的朝向不随之级联。
 */
class BpxTpSolid final : public BpxTpShape
{
public:
    /**
     * @brief 构造一个体（持有外壳句柄）
     * @param id         体标识（非 0）
     * @param outerShell 外壳句柄（拥有引用；借用句柄不参与计数）
     * @param graphToken 所属图令牌；0 表示直接构造、不归属任何图
     * @throw std::invalid_argument Id 为 0 或外壳句柄为空
     */
    BpxTpSolid(
        BpxId id,
        BpxHandle<BpxTpShell> outerShell,
        BpxGraphToken graphToken = 0
    );

    /**
     * @brief 构造一个体（借用外壳）
     * @param id         体标识（非 0）
     * @param outerShell 外壳（非拥有引用，须在体存活期间有效）
     * @param graphToken 所属图令牌；0 表示直接构造、不归属任何图
     * @throw std::invalid_argument Id 为 0
     */
    BpxTpSolid(
        BpxId id,
        const BpxTpShell& outerShell,
        BpxGraphToken graphToken = 0
    );

    BpxTpSolid(const BpxTpSolid&) = delete;
    BpxTpSolid& operator=(const BpxTpSolid&) = delete;

    BpxTpSolid(BpxTpSolid&&) = delete;
    BpxTpSolid& operator=(BpxTpSolid&&) = delete;

    ~BpxTpSolid() = default;

    BpxId Id() const noexcept;

    const BpxTpShell& OuterShell() const noexcept;

    /**
     * @brief 追加一个内壳（空腔边界，持有句柄）
     * @param innerShell 内壳句柄（拥有引用；借用句柄只登记引用）
     * @throw std::invalid_argument 句柄为空，或同一个壳已被外壳/内壳列表登记过
     */
    void AddInnerShell(BpxHandle<BpxTpShell> innerShell);

    /**
     * @brief 追加一个内壳（空腔边界，借用）
     * @param innerShell 内壳（非拥有引用，须在体存活期间有效）
     * @throw std::invalid_argument 同一个壳已被外壳/内壳列表登记过
     */
    void AddInnerShell(const BpxTpShell& innerShell);

    /** @return 内壳数量 */
    std::size_t InnerShellCount() const noexcept;

    /** @brief 取第 index 个内壳 @throw std::out_of_range 下标越界 */
    const BpxTpShell& GetInnerShell(std::size_t index) const;

private:
    // 关系句柄：存储建立的关系持拥有句柄；借用句柄不参与计数。
    BpxHandle<BpxTpShell> m_OuterShell;
    std::vector<BpxHandle<BpxTpShell>> m_InnerShells;
};

}  // namespace BpxNsTopology
#endif //__BpxSolid_H__
