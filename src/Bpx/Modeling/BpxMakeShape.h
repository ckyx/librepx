#ifndef BPX_MODELING_MAKESHAPE_H_INCLUDED
#define BPX_MODELING_MAKESHAPE_H_INCLUDED

#include "BpxResult.h"
#include "BpxShape.h"
#include "BpxNs.h"

namespace BpxNsModeling
{

/// 所有 Maker 的基类：只持有一个结果句柄，形状生命周期由图句柄共享决定
class BpxMakeShape
{
public:
    virtual ~BpxMakeShape() = default;

    /// 返回结果副本；Maker 析构后副本仍然有效
    BpxShape Shape() const noexcept
    {
        return m_Shape.IsNull() ? BpxShape() : *m_Shape;
    }

    /// 以 BpxResult 形式返回结果
    BpxResult<BpxShape> Make() const noexcept
    {
        if (m_Shape.IsNull())
        {
            return BpxFail<BpxShape>(BpxStatus::EmptyShape);
        }
        return BpxOk(*m_Shape);
    }

protected:
    /**
     * @brief 把结果包装成具体类型化句柄
     * @tparam HandleType BpxVertex / BpxEdge / … / BpxCompound
     * @return 空结果返回 EmptyShape；句柄类型校验失败返回 InvalidTopology
     * @note 具体 Maker 的 typed Make() 都通过它实现，类型化句柄的构造函数负责
     *       校验 ShapeType。
     */
    template <typename HandleType>
    BpxResult<HandleType> MakeAs() const noexcept
    {
        if (m_Shape.IsNull())
        {
            return BpxFail<HandleType>(BpxStatus::EmptyShape);
        }
        try
        {
            return BpxOk(HandleType(Shape()));
        }
        catch (...)
        {
            return BpxFail<HandleType>(BpxStatus::InvalidTopology);
        }
    }

    BpxHandle<BpxShape> m_Shape;
};

}  // namespace BpxNsModeling
#endif
