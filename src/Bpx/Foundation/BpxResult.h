#ifndef BPX_FOUNDATION_RESULT_H_INCLUDED
#define BPX_FOUNDATION_RESULT_H_INCLUDED

#include <optional>
#include <stdexcept>
#include <utility>
#include "BpxNs.h"

namespace BpxNsFoundation
{

/// 可恢复失败的状态码；成功为 Ok
enum class BpxStatus
{
    Ok = 0,
    EmptyShape,
    InvalidInput,
    InvalidTopology,
    OutOfRange,
    NotFound,
    Unsupported
};

inline const char* BpxStatusMessage(BpxStatus status) noexcept
{
    switch (status)
    {
    case BpxStatus::Ok: return "ok";
    case BpxStatus::EmptyShape: return "empty shape";
    case BpxStatus::InvalidInput: return "invalid input";
    case BpxStatus::InvalidTopology: return "invalid topology";
    case BpxStatus::OutOfRange: return "out of range";
    case BpxStatus::NotFound: return "not found";
    case BpxStatus::Unsupported: return "unsupported";
    }
    return "unknown";
}

/// 值或状态的二选一；Value() 在失败时抛 std::logic_error
template <typename T>
class BpxResult final
{
public:
    BpxResult(T value)
        : m_Status(BpxStatus::Ok)
        , m_Value(std::move(value))
    {
    }

    BpxResult(BpxStatus status)
        : m_Status(status)
    {
    }

    bool IsOk() const noexcept
    {
        return m_Status == BpxStatus::Ok;
    }

    explicit operator bool() const noexcept
    {
        return IsOk();
    }

    BpxStatus Status() const noexcept
    {
        return m_Status;
    }

    const T& Value() const
    {
        if (!IsOk())
        {
            throw std::logic_error(BpxStatusMessage(m_Status));
        }
        return *m_Value;
    }

    T& Value()
    {
        if (!IsOk())
        {
            throw std::logic_error(BpxStatusMessage(m_Status));
        }
        return *m_Value;
    }

    T ValueOr(T fallback) const
    {
        return IsOk() ? *m_Value : std::move(fallback);
    }

private:
    BpxStatus m_Status;
    std::optional<T> m_Value;
};

template <typename T>
BpxResult<T> BpxOk(T value)
{
    return BpxResult<T>(std::move(value));
}

template <typename T>
BpxResult<T> BpxFail(BpxStatus status)
{
    return BpxResult<T>(status);
}

}  // namespace BpxNsFoundation
#endif
