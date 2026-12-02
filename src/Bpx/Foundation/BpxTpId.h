#ifndef BPX_FOUNDATION_ENTITYID_H_INCLUDED
#define BPX_FOUNDATION_ENTITYID_H_INCLUDED

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <string>
#include "BpxNs.h"

namespace BpxNsFoundation
{

/// 全局实体标识：128 位，进程内唯一；high 预留给持久化/命名空间。
struct BpxTpId
{
    std::uint64_t high = 0;
    std::uint64_t low = 0;

    bool IsNull() const noexcept
    {
        return high == 0 && low == 0;
    }

    explicit operator bool() const noexcept
    {
        return !IsNull();
    }
};

inline bool operator==(const BpxTpId& a, const BpxTpId& b) noexcept
{
    return a.high == b.high && a.low == b.low;
}

inline bool operator!=(const BpxTpId& a, const BpxTpId& b) noexcept
{
    return !(a == b);
}

inline bool operator<(const BpxTpId& a, const BpxTpId& b) noexcept
{
    return a.high < b.high || (a.high == b.high && a.low < b.low);
}

/// 进程级 ID 分配器；0 保留给“无身份”，从 1 开始。
inline std::atomic<std::uint64_t> BpxTpIdCounter{1};

inline BpxTpId BpxMakeTpId() noexcept
{
    std::uint64_t value = 0;
    do
    {
        value = BpxTpIdCounter.fetch_add(1, std::memory_order_relaxed);
    } while (value == 0);

    BpxTpId id;
    id.high = 0;
    id.low = value;
    return id;
}

inline std::string BpxTpIdToString(const BpxTpId& id)
{
    char buffer[40] = {};
    std::snprintf(
        buffer,
        sizeof(buffer),
        "%016llx-%016llx",
        static_cast<unsigned long long>(id.high),
        static_cast<unsigned long long>(id.low));
    return std::string(buffer);
}

}  // namespace BpxNsFoundation

namespace std
{

template <>
struct hash<BpxNsFoundation::BpxTpId>
{
    std::size_t operator()(const BpxNsFoundation::BpxTpId& id) const noexcept
    {
        const std::size_t h1 = std::hash<std::uint64_t>()(id.high);
        const std::size_t h2 = std::hash<std::uint64_t>()(id.low);
        return h1 ^ (h2 + 0x9e3779b97f4a7c15ULL + (h1 << 6) + (h1 >> 2));
    }
};

}  // namespace std
#endif
