/**
 * @file    BpxBPXLog.h
 * @brief   BPX 原生格式读写诊断日志
 * @ingroup BpxIo
 */
#ifndef BPX_IO_BPX_LOG_H_INCLUDED
#define BPX_IO_BPX_LOG_H_INCLUDED

#include <cstddef>
#include <string>
#include <vector>
#include "BpxNs.h"

namespace BpxNsIo
{

enum class BpxBPXLogLevel
{
    Info,
    Warning,
    Error
};

struct BpxBPXLogEntry
{
    BpxBPXLogLevel Level = BpxBPXLogLevel::Info;
    std::size_t Offset = 0;
    std::string Message;
};

class BpxBPXLog
{
public:
    void Clear();

    void Add(BpxBPXLogLevel level,
             const std::string& message,
             std::size_t offset = 0);

    void Info(const std::string& message, std::size_t offset = 0);
    void Warning(const std::string& message, std::size_t offset = 0);
    void Error(const std::string& message, std::size_t offset = 0);

    bool HasErrors() const noexcept;
    bool HasWarnings() const noexcept;

    const std::vector<BpxBPXLogEntry>& Entries() const noexcept;

    std::string ToString() const;

private:
    std::vector<BpxBPXLogEntry> m_Entries;
};

}  // namespace BpxNsIo
#endif // BPX_IO_BPX_LOG_H_INCLUDED
