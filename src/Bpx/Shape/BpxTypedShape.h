/**
 * @file    BpxTypedShape.h
 * @brief   类型化形状句柄（原 8 个 typed 包装类的统一替代）
 * @ingroup Shape
 *
 * @details
 *   重构阶段 2 的 API 冻结：原本 `BpxVertex.h` / `BpxEdge.h` / `BpxCoEdge.h` /
 *   `BpxWire.h` / `BpxFace.h` / `BpxShell.h` / `BpxSolid.h` / `BpxCompound.h`
 *   是八个**逐字相同**的类，只有 `ShapeType` 判据和异常消息里的一个词不同。
 *   现在收敛成一个模板，每个具体类型只是一行别名：
 *
 *   ```cpp
 *   using BpxVertex   = BpxTypedShape<BpxTpVertex,   BpxShapeType::Vertex>;
 *   using BpxEdge     = BpxTypedShape<BpxTpEdge,     BpxShapeType::Edge>;
 *   using BpxCoEdge   = BpxTypedShape<BpxTpCoEdge,   BpxShapeType::CoEdge>;
 *   using BpxWire     = BpxTypedShape<BpxTpWire,     BpxShapeType::Wire>;
 *   using BpxFace     = BpxTypedShape<BpxTpFace,     BpxShapeType::Face>;
 *   using BpxShell    = BpxTypedShape<BpxTpShell,    BpxShapeType::Shell>;
 *   using BpxSolid    = BpxTypedShape<BpxTpSolid,    BpxShapeType::Solid>;
 *   using BpxCompound = BpxTypedShape<BpxTpCompound, BpxShapeType::Compound>;
 *   ```
 *
 * @par 类型校验为什么放在构造期
 *   构造时校验一次 `ShapeType()`，之后 `Data()` / `operator->` 都是
 *   `static_cast`，不需要每取一次就 `dynamic_cast` 或再判类型。装配期的错误
 *   在构造点暴露，比在使用点崩掉好定位。
 *
 * @par 与 BpxShape 的关系
 *   `BpxTypedShape` **不持有所有权**：它把 `BpxShape`（图句柄 + 裸根指针）
 *   按值拿在手里。形状的真实寿命仍由图句柄（`BpxHandle<BpxTpGraph>`）决定，
 *   所以本类型可以随便拷贝，`BpxMakeShape::MakeAs<T>` 也就能按值返回。
 */
#ifndef BPX_SHAPE_TYPEDSHAPE_H_INCLUDED
#define BPX_SHAPE_TYPEDSHAPE_H_INCLUDED

#include "BpxShape.h"
#include "BpxTpShape.h"

#include "BpxTpCoEdge.h"
#include "BpxTpCompound.h"
#include "BpxTpEdge.h"
#include "BpxTpFace.h"
#include "BpxTpShell.h"
#include "BpxTpSolid.h"
#include "BpxTpVertex.h"
#include "BpxTpWire.h"

#include <stdexcept>
#include "BpxNs.h"

namespace BpxNsShape
{

/**
 * @brief 把 BpxShape 绑定到某个具体拓扑实体类型
 * @tparam TpType 实体类（BpxTpVertex … BpxTpCompound）
 * @tparam Kind   该实体在 `BpxShapeType` 里的取值，构造期用来校验
 */
template <typename TpType, BpxShapeType Kind>
class BpxTypedShape final
{
public:
    BpxTypedShape() noexcept = default;

    /**
     * @brief 由通用形状句柄构造
     * @throw std::invalid_argument 形状非空且类型不是 `Kind`
     * @note 空形状允许通过（`IsNull()` 为真），这样 `BpxResult` 的失败分支
     *       也能安全地装进类型化句柄
     */
    explicit BpxTypedShape(const BpxShape& shape)
        : m_Shape(shape)
    {
        if (!m_Shape.IsNull() && m_Shape.ShapeType() != Kind)
            throw std::invalid_argument(
                "BpxTypedShape: shape does not match the expected type");
    }

    const BpxShape& Shape() const noexcept
    {
        return m_Shape;
    }

    bool IsNull() const noexcept
    {
        return m_Shape.IsNull();
    }

    explicit operator bool() const noexcept
    {
        return !IsNull();
    }

    /// 类型化裸指针；构造期已校验类型，故为 static_cast
    const TpType* Data() const noexcept
    {
        return static_cast<const TpType*>(m_Shape.Get());
    }

    const TpType* operator->() const noexcept
    {
        return Data();
    }

    const TpType& operator*() const noexcept
    {
        return *Data();
    }

private:
    BpxShape m_Shape;
};

using BpxVertex = BpxTypedShape<BpxTpVertex, BpxShapeType::Vertex>;
using BpxEdge = BpxTypedShape<BpxTpEdge, BpxShapeType::Edge>;
using BpxCoEdge = BpxTypedShape<BpxTpCoEdge, BpxShapeType::CoEdge>;
using BpxWire = BpxTypedShape<BpxTpWire, BpxShapeType::Wire>;
using BpxFace = BpxTypedShape<BpxTpFace, BpxShapeType::Face>;
using BpxShell = BpxTypedShape<BpxTpShell, BpxShapeType::Shell>;
using BpxSolid = BpxTypedShape<BpxTpSolid, BpxShapeType::Solid>;
using BpxCompound = BpxTypedShape<BpxTpCompound, BpxShapeType::Compound>;

}  // namespace BpxNsShape
#endif  // BPX_SHAPE_TYPEDSHAPE_H_INCLUDED
