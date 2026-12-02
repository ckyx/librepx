/**
 * @file    BpxRefCounted.cpp
 * @brief   BpxRefCounted 的实现：原子计数与自销毁
 */
#include "BpxRefCounted.h"

#include <cassert>
#include "BpxNs.h"

namespace BpxNsFoundation
{

BpxRefCounted::BpxRefCounted(const BpxRefCounted&) noexcept
    : m_RefCount(0)
{
}

BpxRefCounted& BpxRefCounted::operator=(const BpxRefCounted&) noexcept
{
    // 引用计数描述的是“这个对象被几个句柄拥有”，不属于可拷贝的业务状态
    return *this;
}

void BpxRefCounted::IncRef() const noexcept
{
    m_RefCount.fetch_add(1, std::memory_order_relaxed);
}

bool BpxRefCounted::DecRef() const noexcept
{
    const long previous = m_RefCount.fetch_sub(1, std::memory_order_acq_rel);

    assert(previous > 0 && "BpxRefCounted: reference count underflow");

    if (previous == 1)
    {
        delete this;
        return true;
    }

    return false;
}

long BpxRefCounted::RefCount() const noexcept
{
    return m_RefCount.load(std::memory_order_relaxed);
}
}  // namespace BpxNsFoundation

