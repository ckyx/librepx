/**
 * @file    BpxSTLLog.h
 * @brief   STL 读写诊断日志
 * @ingroup BpxIo
 */
#ifndef BPX_IO_STL_LOG_H_INCLUDED
#define BPX_IO_STL_LOG_H_INCLUDED

#include <cstddef>
#include <string>
#include <vector>
#include "BpxNs.h"

namespace BpxNsIo
{

enum class BpxSTLLogLevel
{
    Info,
    Warning,
    Error
};

struct BpxSTLLogEntry
{
    BpxSTLLogLevel Level = BpxSTLLogLevel::Info;
    /// 出问题的字节偏移（二进制）或面片序号（ASCII）
    std::size_t Offset = 0;
    std::string Message;
};

class BpxSTLLog
{
public:
    void Clear();

    void Add(BpxSTLLogLevel level,
             const std::string& message,
             std::size_t offset = 0);

    void Info(const std::string& message, std::size_t offset = 0);
    void Warning(const std::string& message, std::size_t offset = 0);
    void Error(const std::string& message, std::size_t offset = 0);

    bool HasErrors() const noexcept;
    bool HasWarnings() const noexcept;

    const std::vector<BpxSTLLogEntry>& Entries() const noexcept;

    std::string ToString() const;

private:
    std::vector<BpxSTLLogEntry> m_Entries;
};

}  // namespace BpxNsIo
#endif // BPX_IO_STL_LOG_H_INCLUDED
