/**
 * @file    BpxRefCounted.h
 * @brief   侵入式引用计数基类：与 BpxHandle 配套，提供对象自身的原子计数
 * @ingroup Common
 *
 * @details
 *   这是 librepx 向 OCC 式“句柄共享拓扑”演进的第一块基础设施。与
 *   `std::shared_ptr` 的控制块方案不同，计数直接放在对象内部（intrusive），
 *   因此：
 *
 *   - 一个对象只有一份计数，句柄之间共享的是同一个 `BpxRefCounted` 子对象；
 *   - 不需要额外的控制块分配，句柄本身只有一个裸指针大小；
 *   - 支持从裸指针构造句柄（`BpxHandle<T>(ptr)` 会立即把计数加到 1）。
 *
 *   计数语义：
 *   - 构造后计数为 0，表示“还没有任何句柄拥有它”；
 *   - `BpxHandle` 构造/拷贝时 `IncRef()`，析构/重置时 `DecRef()`；
 *   - `DecRef()` 把计数减到 0 时**删除对象自身**（`delete this`），
 *     因此被句柄管理的对象必须分配在堆上，不能是栈对象或数组成员；
 *   - 计数使用 `std::atomic<long>`，多线程同时增减是安全的；但同一个句柄对象
 *     的读改写仍需调用方同步。
 *
 * @par 拷贝语义
 *   拷贝构造把新对象的计数置 0（副本默认无主），拷贝赋值不改动计数。
 *   这与“拷贝一个实体”的直觉一致：副本需要重新被句柄接管才会存活。
 *
 * @par 继承要求
 *   任何要通过 `BpxHandle<T>` 管理的类型都必须以 `BpxRefCounted` 为（直接或间接）
 *   基类，且析构函数可访问（推荐 `virtual`，保证通过基类删除时派生析构被调用）。
 *
 * @code
 *   class BpxFoo : public BpxRefCounted { ... };
 *
 *   BpxHandle<BpxFoo> foo(new BpxFoo());   // 计数 1
 *   {
 *       BpxHandle<BpxFoo> copy = foo;      // 计数 2
 *   }                                      // 计数 1
 *   foo.Reset();                           // 计数 0，对象销毁
 * @endcode
 */
#ifndef BPX_COMMON_REFCOUNTED_H_INCLUDED
#define BPX_COMMON_REFCOUNTED_H_INCLUDED

#include <atomic>
#include "BpxNs.h"

namespace BpxNsFoundation
{

class BpxRefCounted
{
public:
    BpxRefCounted() noexcept = default;

    /**
     * @brief 拷贝构造：副本计数从 0 开始，与源对象的引用状态无关
     */
    BpxRefCounted(const BpxRefCounted&) noexcept;

    /**
     * @brief 拷贝赋值：不改变本对象的引用计数，只复制派生类数据
     */
    BpxRefCounted& operator=(const BpxRefCounted&) noexcept;

    virtual ~BpxRefCounted() = default;

    /**
     * @brief 计数加一
     * @note  relaxed 足够：增加强引用不需要与其它线程建立同步。
     */
    void IncRef() const noexcept;

    /**
     * @brief 计数减一；减到 0 时删除对象自身
     * @return true 表示本次调用销毁了对象（此后不得再访问 this）
     * @note  使用 acq_rel，保证最后一个引用释放前的写入对销毁路径可见。
     * @warning 只能对堆对象调用；计数已为 0 时再减属于逻辑错误（Debug 下断言）。
     */
    bool DecRef() const noexcept;

    /** @return 当前引用计数（仅用于诊断，不能作为同步依据） */
    long RefCount() const noexcept;

private:
    mutable std::atomic<long> m_RefCount{0};   ///< 0 表示尚未被任何句柄接管
};

}  // namespace BpxNsFoundation
#endif // BPX_COMMON_REFCOUNTED_H_INCLUDED
