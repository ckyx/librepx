/**
 * @file    BpxSTEPLog.h
 * @brief   STEP 读写诊断日志
 * @ingroup BpxIo
 */
#ifndef BPX_IO_STEP_LOG_H_INCLUDED
#define BPX_IO_STEP_LOG_H_INCLUDED

#include "BpxCore.h"

#include <cstddef>
#include <string>
#include <vector>
#include "BpxNs.h"

namespace BpxNsIo
{

enum class BpxSTEPLogLevel
{
    Info,
    Warning,
    Error
};

struct BpxSTEPLogEntry
{
    BpxSTEPLogLevel Level = BpxSTEPLogLevel::Info;
    std::size_t Line = 0;
    BpxId EntityId = 0;
    std::string Message;
};

class BpxSTEPLog
{
public:
    void Clear();

    void Add(BpxSTEPLogLevel level,
             const std::string& message,
             std::size_t line = 0,
             BpxId entityId = 0);

    void Info(const std::string& message, std::size_t line = 0, BpxId entityId = 0);
    void Warning(const std::string& message, std::size_t line = 0, BpxId entityId = 0);
    void Error(const std::string& message, std::size_t line = 0, BpxId entityId = 0);

    bool HasErrors() const noexcept;
    bool HasWarnings() const noexcept;

    const std::vector<BpxSTEPLogEntry>& Entries() const noexcept;

    std::string ToString() const;

private:
    std::vector<BpxSTEPLogEntry> m_Entries;
};

}  // namespace BpxNsIo
#endif // BPX_IO_STEP_LOG_H_INCLUDED
