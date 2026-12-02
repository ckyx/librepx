#ifndef BPX_SHAPE_H_INCLUDED
#define BPX_SHAPE_H_INCLUDED

#include "BpxHandle.h"
#include "BpxRefCounted.h"
#include "BpxTpGraph.h"
#include "BpxTpShape.h"

#include <utility>
#include "BpxNs.h"

namespace BpxNsShape
{

class BpxShape final : public BpxRefCounted
{
public:
    BpxShape() noexcept = default;

    BpxShape(BpxHandle<BpxTpGraph> rep, BpxTpShape* root) noexcept
        : m_Rep(std::move(rep))
        , m_Root(root)
    {
    }

    bool IsNull() const noexcept
    {
        return m_Root == nullptr || m_Root->IsNull();
    }

    BpxShapeType ShapeType() const noexcept
    {
        return m_Root != nullptr ? m_Root->ShapeType() : BpxShapeType::Null;
    }

    BpxId Id() const noexcept
    {
        return m_Root != nullptr ? m_Root->Id() : 0;
    }

    BpxOrientation Orientation() const noexcept
    {
        return m_Root != nullptr ? m_Root->Orientation() : BpxOrientation::Forward;
    }

    BpxTpShape* Get() const noexcept
    {
        return m_Root;
    }

    /// 装配期设置根实体（不转移所有权）
    void SetRoot(BpxTpShape* root) noexcept
    {
        m_Root = root;
    }

    BpxTpGraph* Rep() const noexcept
    {
        return m_Rep.Get();
    }

    bool IsSame(const BpxShape& other) const noexcept
    {
        return m_Root != nullptr
            && m_Root == other.m_Root
            && m_Rep == other.m_Rep;
    }

    explicit operator bool() const noexcept
    {
        return !IsNull();
    }

private:
    BpxHandle<BpxTpGraph> m_Rep;
    BpxTpShape* m_Root = nullptr;
};

}  // namespace BpxNsShape
#endif
