/**
 * @file    BpxHandle.h
 * @brief   侵入式引用计数句柄：OCC `Handle(T)` 的 Bpx 对应物
 * @ingroup Common
 *
 * @details
 *   `BpxHandle<T>` 是只含一个裸指针的轻量句柄，引用计数由对象自身的
 *   `BpxRefCounted` 基类维护。它解决的是“拓扑实体如何跨构造器共享且自动保活”：
 *
 *   - 父实体持有子实体句柄（`Wire → CoEdge → Edge → Vertex/Curve`），
 *     父实体存活期间子图不会被销毁；
 *   - 拷贝句柄只增加计数，不复制对象；`IsSame` 式的身份比较就是底层指针相等；
 *   - 不再需要把 `BpxTpStorage&` 传进每个 Maker，也没有中央仓储销毁后整棵树失效的问题；
 *   - 需要独立副本时显式深拷贝（后续由 Copier/Clone 负责），而不是构造器隐式复制。
 *
 *   句柄本身不拥有“计数”的所有权语义之外的东西：`Reset()` 只是释放一个引用，
 *   最后一个引用释放时对象通过 `BpxRefCounted::DecRef()` 自销毁。
 *
 * @par 计数规则
 *   | 操作 | 计数变化 |
 *   | --- | --- |
 *   | `BpxHandle(T* ptr)` | +1（`new` 出来的对象从 0 变 1） |
 *   | 拷贝构造 / 拷贝赋值 | +1 |
 *   | 移动构造 / 移动赋值 | 不变，源句柄置空 |
 *   | 析构 / `Reset()` | -1，减到 0 时销毁对象 |
 *   | `Release()` | 不变，句柄放弃引用并把裸指针交给调用方 |
 *
 * @par 线程安全
 *   计数增减是原子操作，多个**不同**句柄对象可以在不同线程同时拷贝/析构；
 *   同一个句柄对象的并发读写仍需调用方加锁。
 *
 * @par 使用约束
 *   - `T` 必须以 `BpxRefCounted` 为基类，且对象必须分配在堆上；
 *   - 不要用句柄管理栈对象、数组元素或已经由其它机制销毁的对象；
 *   - 空句柄的 `operator->` / `operator*` 是未定义行为，调用前用 `IsNull()` 判断。
 *
 * @code
 *   class BpxFoo : public BpxRefCounted { public: int Value = 0; };
 *
 *   BpxHandle<BpxFoo> foo = BpxMakeHandle<BpxFoo>();
 *   BpxHandle<BpxFoo> bar = foo;          // 计数 2
 *   bar->Value = 42;
 *   bar.Reset();                          // 计数 1
 *   // foo 仍有效，最后一个句柄析构时对象销毁
 * @endcode
 */
#ifndef BPX_COMMON_HANDLE_H_INCLUDED
#define BPX_COMMON_HANDLE_H_INCLUDED

#include "BpxRefCounted.h"

#include <cstddef>
#include <functional>
#include <type_traits>
#include <utility>
#include "BpxNs.h"

namespace BpxNsFoundation
{

enum class BpxBorrowTag
{
    Borrow
};

template <class T>
class BpxHandle
{
public:
    using element_type = T;

    /// 空句柄
    BpxHandle() noexcept = default;

    /// 空句柄（允许 `BpxHandle<T> h = nullptr;`）
    BpxHandle(std::nullptr_t) noexcept
    {
    }

    /**
     * @brief 接管一个裸指针并增加计数
     * @param object 堆对象；可为 nullptr
     * @note  对象计数从 0 变 1；若对象已被其它句柄持有，计数再加一。
     */
    explicit BpxHandle(T* object) noexcept
        : m_Ptr(object)
        , m_Own(true)
    {
        if (m_Ptr != nullptr)
        {
            m_Ptr->IncRef();
        }
    }

    /// 借用：不增加计数，析构时也不减计数（对象生命周期由调用方保证）
    BpxHandle(T* object, BpxBorrowTag) noexcept
        : m_Ptr(object)
        , m_Own(false)
    {
    }

    /// 拷贝构造：共享同一对象，计数 +1
    BpxHandle(const BpxHandle& other) noexcept
        : m_Ptr(other.m_Ptr)
        , m_Own(other.m_Own)
    {
        if (m_Own && m_Ptr != nullptr)
        {
            m_Ptr->IncRef();
        }
    }

    /// 移动构造：转移引用，计数不变，源句柄置空
    BpxHandle(BpxHandle&& other) noexcept
        : m_Ptr(other.m_Ptr)
        , m_Own(other.m_Own)
    {
        other.m_Ptr = nullptr;
        other.m_Own = true;
    }

    /**
     * @brief 由可转换类型的句柄构造（派生 → 基类、非 const → const）
     * @note 只允许指针可隐式转换的类型对，避免误接无关类型。
     */
    template <class U,
              typename std::enable_if<std::is_convertible<U*, T*>::value, int>::type = 0>
    BpxHandle(const BpxHandle<U>& other) noexcept
        : m_Ptr(other.Get())
        , m_Own(!other.IsBorrowed())
    {
        if (m_Own && m_Ptr != nullptr)
        {
            m_Ptr->IncRef();
        }
    }

    /// 析构：释放本句柄持有的一份引用
    ~BpxHandle()
    {
        Reset();
    }

    /// 拷贝赋值：先增加对方的计数，再释放自己原有的引用（自赋值安全）
    BpxHandle& operator=(const BpxHandle& other) noexcept
    {
        if (this == &other)
        {
            return *this;
        }

        T* incoming = other.m_Ptr;
        const bool incomingOwn = other.m_Own;

        if (incomingOwn && incoming != nullptr)
        {
            incoming->IncRef();
        }

        T* previous = m_Ptr;
        const bool previousOwn = m_Own;
        m_Ptr = incoming;
        m_Own = incomingOwn;

        if (previousOwn && previous != nullptr)
        {
            previous->DecRef();
        }

        return *this;
    }

    /// 移动赋值：释放原有引用后接管对方指针
    BpxHandle& operator=(BpxHandle&& other) noexcept
    {
        if (this != &other)
        {
            Reset();
            m_Ptr = other.m_Ptr;
            m_Own = other.m_Own;
            other.m_Ptr = nullptr;
            other.m_Own = true;
        }

        return *this;
    }

    /// 由可转换类型的句柄赋值
    template <class U,
              typename std::enable_if<std::is_convertible<U*, T*>::value, int>::type = 0>
    BpxHandle& operator=(const BpxHandle<U>& other) noexcept
    {
        BpxHandle temporary(other);
        Swap(temporary);
        return *this;
    }

    /**
     * @brief 释放本句柄的引用
     * @note 若这是最后一个引用，对象立即销毁；句柄变为空。
     */
    void Reset() noexcept
    {
        if (m_Ptr != nullptr)
        {
            T* released = m_Ptr;
            const bool own = m_Own;
            m_Ptr = nullptr;
            m_Own = true;
            if (own)
            {
                released->DecRef();
            }
        }
    }

    /**
     * @brief 放弃引用但不减计数，把裸指针交给调用方
     * @return 底层对象指针；调用方接管后必须自行 `DecRef()` 或 `delete`
     * @note 句柄本身变为空；这是转移所有权的低层操作，谨慎使用。
     */
    T* Release() noexcept
    {
        T* released = m_Ptr;
        m_Ptr = nullptr;
        return released;
    }

    /// 与另一个句柄交换引用（计数不变）
    void Swap(BpxHandle& other) noexcept
    {
        T* temporary = m_Ptr;
        m_Ptr = other.m_Ptr;
        other.m_Ptr = temporary;

        const bool own = m_Own;
        m_Own = other.m_Own;
        other.m_Own = own;
    }

    /// 底层指针（可能为 nullptr）
    T* Get() const noexcept
    {
        return m_Ptr;
    }

    /// 成员访问；空句柄调用是未定义行为
    T* operator->() const noexcept
    {
        return m_Ptr;
    }

    /// 解引用；空句柄调用是未定义行为
    T& operator*() const noexcept
    {
        return *m_Ptr;
    }

    /// 是否非空
    explicit operator bool() const noexcept
    {
        return m_Ptr != nullptr;
    }

    bool IsNull() const noexcept
    {
        return m_Ptr == nullptr;
    }

    bool IsBorrowed() const noexcept
    {
        return !m_Own;
    }

    /// 当前引用计数；空句柄返回 0
    long UseCount() const noexcept
    {
        return (m_Ptr != nullptr) ? m_Ptr->RefCount() : 0;
    }

    /**
     * @brief 向下转型（RTTI 语义，失败返回空句柄）
     * @tparam U 目标类型，必须与 T 多态相关
     */
    template <class U>
    static BpxHandle<U> DownCast(const BpxHandle& handle) noexcept
    {
        return BpxHandle<U>(dynamic_cast<U*>(handle.Get()));
    }

    template <class U>
    bool operator==(const BpxHandle<U>& other) const noexcept
    {
        return static_cast<const void*>(m_Ptr) ==
               static_cast<const void*>(other.Get());
    }

    bool operator==(std::nullptr_t) const noexcept
    {
        return m_Ptr == nullptr;
    }

    template <class U>
    bool operator!=(const BpxHandle<U>& other) const noexcept
    {
        return !(*this == other);
    }

    bool operator!=(std::nullptr_t) const noexcept
    {
        return m_Ptr != nullptr;
    }

    /// 按地址排序，便于放入有序容器
    template <class U>
    bool operator<(const BpxHandle<U>& other) const noexcept
    {
        return std::less<const void*>()(static_cast<const void*>(m_Ptr),
                                        static_cast<const void*>(other.Get()));
    }

private:
    T* m_Ptr = nullptr;   ///< 本句柄持有该对象的一份引用计数
    bool m_Own = true;    ///< false 表示借用，不参与计数
};

/**
 * @brief 在堆上构造对象并用句柄接管（计数 1）
 * @tparam T    对象类型，必须以 BpxRefCounted 为基类
 * @tparam Args 构造参数
 * @return 持有新对象的句柄
 */
template <class T, class... Args>
BpxHandle<T> BpxMakeHandle(Args&&... args)
{
    return BpxHandle<T>(new T(std::forward<Args>(args)...));
}

}  // namespace BpxNsFoundation

namespace std
{

template <class T>
struct hash<BpxNsFoundation::BpxHandle<T>>
{
    std::size_t operator()(const BpxNsFoundation::BpxHandle<T>& handle) const noexcept
    {
        return std::hash<const void*>()(static_cast<const void*>(handle.Get()));
    }
};

}  // namespace std
#endif // BPX_COMMON_HANDLE_H_INCLUDED
