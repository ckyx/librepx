#ifndef __BpxFace_H__
#define __BpxFace_H__

#include "BpxCore.h"
#include "BpxHandle.h"
#include "BpxTpShape.h"
#include "BpxSurface3d.h"
#include "BpxTpWire.h"

#include <cstddef>
#include <vector>
#include "BpxNs.h"

namespace BpxNsTopology
{

/** @brief 面的拓扑标识类型（BpxId 的别名，保留旧名以兼容既有调用） */
using FaceId = BpxId;

/**
 * @brief 面方向（BpxOrientation 的别名，保留旧名以兼容既有调用）
 */
using FaceOrientation = BpxOrientation;

/**
 * @note 面是 BpxTpShape 的派生实体（BpxShapeType::Face）。Reverse() 翻转方向标记后，
 *       Normal() 自动取反（几何曲面本身不动）。
 *       面以句柄引用曲面、外环与内环：由上层拓扑存储建立的关系持拥有句柄，
 *       借用句柄只登记引用、不参与计数。
 */
class BpxTpFace final : public BpxTpShape
{
public:

    /**
     * @brief 构造一个面（持有句柄）
     * @param id          面标识（非 0）
     * @param surface     几何曲面句柄（拥有引用；借用句柄不参与计数）
     * @param outerWire   外边界线框句柄（拥有引用；必须是闭合线框）
     * @param orientation 面方向
     * @param graphToken  所属图令牌；0 表示直接构造、不归属任何图
     * @throw std::invalid_argument Id 为 0、句柄为空，或外环绕框未闭合
     */
    BpxTpFace(
        BpxId id,
        BpxHandle<BpxSurface3d> surface,
        BpxHandle<BpxTpWire> outerWire,
        FaceOrientation orientation,
        BpxGraphToken graphToken = 0
    );

    /**
     * @brief 构造一个面（借用曲面与外环）
     * @param id          面标识（非 0）
     * @param surface     几何曲面（非拥有引用，须在面生命周期内有效）
     * @param outerWire   外边界线框（非拥有引用，必须是闭合线框）
     * @param orientation 面方向
     * @param graphToken  所属图令牌；0 表示直接构造、不归属任何图
     * @throw std::invalid_argument Id 为 0，或外环绕框未闭合
     */
    BpxTpFace(
        BpxId id,
        const BpxSurface3d& surface,
        const BpxTpWire& outerWire,
        FaceOrientation orientation,
        BpxGraphToken graphToken = 0
    );

    BpxTpFace(const BpxTpFace&) = delete;
    BpxTpFace& operator=(const BpxTpFace&) = delete;
    BpxTpFace(BpxTpFace&&) = delete;
    BpxTpFace& operator=(BpxTpFace&&) = delete;

    ~BpxTpFace() = default;

    BpxId Id() const noexcept;
    const BpxSurface3d& Surface() const noexcept;
    const BpxTpWire& OuterWire() const noexcept;
    BpxVector3d Normal(double u, double v) const;

    /**
     * @brief 追加一条内边界线框（孔洞，持有句柄）
     * @param innerWire 内环线框句柄（拥有引用；必须是闭合线框）
     * @throw std::invalid_argument 句柄为空或内环未闭合
     * @note  同一内环重复追加仅会重复引用。
     */
    void AddInnerWire(BpxHandle<BpxTpWire> innerWire);

    /**
     * @brief 追加一条内边界线框（孔洞，借用）
     * @param innerWire 内环线框（非拥有引用，必须是闭合线框）
     * @throw std::invalid_argument 内环未闭合
     * @note  面只登记借用引用，所有权仍在上层存储。
     */
    void AddInnerWire(const BpxTpWire& innerWire);

    /** @return 内边界线框数量 */
    std::size_t InnerWireCount() const noexcept;

    /** @brief 取第 index 条内边界线框 @throw std::out_of_range 下标越界 */
    const BpxTpWire& GetInnerWire(std::size_t index) const;
    /**
     * @brief 面内所有共边是否都带 pcurve
     * @return 外环与全部内环的每条 CoEdge 都有 pcurve 时返回 true
     * @note  空环（无 CoEdge）视为满足；只检查存在性，不校验参数一致性。
     */
    bool HasPCurves() const noexcept;    /**
     * @brief 翻转面方向
     * @details 只翻基类标记，曲面与外边界线框保持不变；Normal() 随之取反。
     */
    void Reverse() override;

private:
    // 关系句柄：存储建立的关系持拥有句柄；借用句柄不参与计数。
    BpxHandle<BpxSurface3d> m_Surface;
    BpxHandle<BpxTpWire> m_OuterWire;
    std::vector<BpxHandle<BpxTpWire>> m_InnerWires;
};

}  // namespace BpxNsTopology
#endif //__BpxFace_H__
