#ifndef __BpxShell_H__
#define __BpxShell_H__

#include "BpxCore.h"
#include "BpxHandle.h"
#include "BpxTpFace.h"
#include "BpxTpShape.h"

#include <cstddef>
#include <vector>
#include "BpxNs.h"

namespace BpxNsTopology
{

/** @brief 壳的拓扑标识类型（BpxId 的别名，保留旧名以兼容既有调用） */
using ShellId = BpxId;

/**
 * @note 壳是 BpxTpShape 的派生实体（BpxShapeType::Shell）。它按顺序以句柄引用若干面：
 *       由上层拓扑存储建立的关系持拥有句柄，借用句柄只登记引用、不参与计数。
 *       Reverse() 只翻自身方向标记；各面的朝向是否随壳一起翻转由上层按需调用
 *       BpxTpFace::Reverse()。
 */
class BpxTpShell final : public BpxTpShape
{
public:
    explicit BpxTpShell(BpxId id, BpxGraphToken graphToken = 0);
    
    BpxTpShell(const BpxTpShell&) = delete;
    BpxTpShell& operator=(const BpxTpShell&) = delete;
    BpxTpShell(BpxTpShell&&) = delete;
    BpxTpShell& operator=(BpxTpShell&&) = delete;
    ~BpxTpShell() = default;

    BpxId Id() const noexcept;

    /**
     * @brief 追加一个面（持有句柄）
     * @param face 面句柄（拥有引用；借用句柄只登记引用）
     * @throw std::invalid_argument 句柄为空，或同一个面已被追加过（按对象地址判重）
     */
    void AddFace(BpxHandle<BpxTpFace> face);

    /**
     * @brief 追加一个面（借用）
     * @param face 面（非拥有引用，须在本壳存活期间有效）
     * @throw std::invalid_argument 同一个面已被追加过（按对象地址判重）
     */
    void AddFace(const BpxTpFace& face);

    /** @return 面句柄列表（只读） */
    const std::vector<BpxHandle<BpxTpFace>>& Faces() const noexcept;

    std::size_t FaceCount() const noexcept;
    const BpxTpFace& GetFace(std::size_t index) const;
    bool IsEmpty() const noexcept;

private:
    // 关系句柄：存储建立的关系持拥有句柄；借用句柄不参与计数。
    std::vector<BpxHandle<BpxTpFace>> m_Faces;
};

}  // namespace BpxNsTopology
#endif // __BpxShell_H__
