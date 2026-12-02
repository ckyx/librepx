/**
 * @file    BpxTpShape.h
 * @brief   拓扑实体公共基类（BREP 形状根的抽象接口）
 * @ingroup Topology
 *
 * @details
 *   本库的拓扑实体（顶点、边、共边、线框、面、壳、体）共享同一套「身份 + 方向」语义：
 *   - 身份：每个实体有一个进程级唯一的 128 位全局标识（BpxTpId），IsSame 以它为准；
 *     局部 Id 与 BpxGraphToken 保留为图归属/编号的兼容字段；
 *   - 方向：实体相对其几何载体的走向（Forward / Reversed）。
 *   BpxTpShape 把这几件事收敛到一处，派生类不再各自保存 m_Id / m_Orientation，也不再有
 *   BpxEdgeOrientation、CoEdgeOrientation、FaceOrientation 这类按类分裂的方向枚举
 *   （它们保留为 BpxOrientation 的别名，见各实体头文件）。
 *
 *   基类同时提供统一的判定入口：
 *   - IsSame：两个句柄是否指向**同一个拓扑实体**（全局 BpxTpId 相同，忽略方向）；
 *   - IsEqual：在 IsSame 的基础上再要求**方向相同**。
 *   这与 BREP 内核的通行语义一致：同一张面被复用两次，方向相反时 IsSame 为真、
 *   IsEqual 为假；不同图里编号相同的两个实体则永远不是同一实体。
 *
 * @par 空形状
 *   未指派局部 Id（Id == 0）或类型为 BpxShapeType::Null 的实体视为空形状，IsNull()
 *   为真。BpxTpVertex 允许以纯位置构造（Id 留 0），此时它是空形状，直到由
 *   BpxTpStorage 指派标识。
 *
 * @par 方向语义
 *   Reverse() 翻转方向标记。各派生类按自身几何含义补充：
 *   - BpxTpVertex：点没有方向，Reverse() 为空操作，Orientation() 恒为 Forward；
 *   - BpxTpEdge / BpxTpCoEdge / BpxTpFace：只翻标记，起止顶点与法向随之换算；
 *   - BpxTpWire：倒序排列 CoEdge 并同时翻转每个 CoEdge，再翻自身标记；
 *   - BpxTpShell / BpxTpSolid：只翻自身标记（面朝向的级联由上层按需展开）。
 *
 * @par 复制语义
 *   基类的拷贝构造/拷贝赋值是 protected 的：派生类可以按自己的规则决定是否可拷贝
 *   （BpxTpVertex 保持可拷贝的纯值语义，其余实体显式禁用拷贝），但**不允许通过基类
 *   按值切片**，避免把多态对象截断成 BpxTpShape。
 *
 * @par 线程安全与异常
 *   访问器均为 const 且不抛异常；Reverse() 可能被多线程读并发时需由调用方加同步。
 *   基类构造、析构不抛异常。
 */
#ifndef BPX_TOPOLOGY_SHAPE_H_INCLUDED
#define BPX_TOPOLOGY_SHAPE_H_INCLUDED

#include "BpxCore.h"
#include "BpxTpId.h"
#include "BpxTolerance.h"
#include "BpxRefCounted.h"
#include "BpxNs.h"

namespace BpxNsTopology
{

/**
 * @brief 拓扑实体类型
 * @details Null 表示未定型（仅用于默认/占位场景），其余与各实体类一一对应。
 */
enum class BpxShapeType
{
    Null,
    Vertex,
    Edge,
    CoEdge,
    Wire,
    Face,
    Shell,
    Solid,
    Compound
};

/**
 * @brief 实体方向
 * @details
 *   Forward ：实体走向与其几何载体（曲线参数增向 / 曲面法向 / 线框首尾）一致；
 *   Reversed：与几何载体相反。
 */
enum class BpxOrientation
{
    Forward,
    Reversed
};

class BpxTpShape : public BpxRefCounted
{
public:
    virtual ~BpxTpShape() = default;

    /**
     * @brief  是否为空形状
     * @return 类型为 BpxShapeType::Null 或标识未指派（0）时为 true
     * @note   空形状没有可用身份，IsSame 对空形状恒为 false（含空形状与自身比较）
     */
    bool IsNull() const noexcept;

    /**
     * @brief  取实体类型
     * @return 构造时确定的 BpxShapeType，实体生命周期内不变
     */
    BpxShapeType ShapeType() const noexcept;

    /**
     * @brief  取当前方向
     * @return Forward 或 Reversed；BpxTpVertex 恒为 Forward
     */
    BpxOrientation Orientation() const noexcept;

    /// 局部拓扑标识（兼容字段；0 表示未分配；身份请用 TpId）
    BpxId Id() const noexcept
    {
        return m_Id;
    }

    /// 所属图的身份令牌（兼容字段；0 表示直接构造、不归属任何图）
    BpxGraphToken GraphToken() const noexcept
    {
        return m_GraphToken;
    }

    /// 全局实体标识（进程内唯一）
    const BpxTpId& TpId() const noexcept
    {
        return m_TpId;
    }

    /// 实体容差（线性 mm + 角度 rad）
    const BpxTolerance& Tolerance() const noexcept
    {
        return m_Tolerance;
    }

    /**
     * @brief 翻转方向
     * @details 只翻基类标记；派生类覆写后按自身几何含义同步（见文件头「方向语义」）。
     * @note  方向翻转不改变 TpId，因此 IsSame 不受影响、IsEqual 会随之改变。
     */
    virtual void Reverse();

    /**
     * @brief  判定是否为同一个拓扑实体
     * @param  other 待比较的实体（可为任意派生类型）
     * @return BpxTpId 相同且两者都不为空时为 true；空形状恒为 false
     * @note   忽略方向：方向相反的两个引用仍指向同一实体，IsSame 为真。
     */
    bool IsSame(const BpxTpShape& other) const noexcept;

    /**
     * @brief  判定是否既同一实体又同方向
     * @param  other 待比较的实体
     * @return IsSame(other) 为真且 Orientation() 相同时为 true
     */
    bool IsEqual(const BpxTpShape& other) const noexcept;

protected:
    /**
     * @brief 由派生类指定类型、标识、方向与所属图
     * @param type        实体类型（不得为 Null，由派生类固定传入）
     * @param id          局部拓扑标识；0 表示未指派（空形状）
     * @param orientation 初始方向
     * @param graphToken  所属图令牌（兼容字段）；0 表示直接构造、不归属任何图
     * @note  全局 BpxTpId 在构造时自动生成；拷贝构造会共享同一个 BpxTpId。
     */
    BpxTpShape(BpxShapeType type,
             BpxId id,
             BpxOrientation orientation = BpxOrientation::Forward,
             BpxGraphToken graphToken = 0,
             BpxTolerance tolerance = BpxDefaultTolerance()) noexcept;

    // 仅对派生类开放拷贝：禁止把多态实体切片成 BpxTpShape（见文件头「复制语义」）
    BpxTpShape(const BpxTpShape&) = default;
    BpxTpShape& operator=(const BpxTpShape&) = default;

    BpxId m_Id;                ///< 拓扑标识；0 表示尚未分配
    BpxOrientation m_Orientation;      ///< 当前方向
    BpxGraphToken m_GraphToken;        ///< 所属图令牌；0 表示未归属任何图
    BpxTpId m_TpId;                    ///< 全局实体标识
    BpxTolerance m_Tolerance;          ///< 实体容差

private:
    BpxShapeType m_Type;               ///< 实体类型，构造后不变
};

}  // namespace BpxNsTopology
#endif // BPX_TOPOLOGY_SHAPE_H_INCLUDED
