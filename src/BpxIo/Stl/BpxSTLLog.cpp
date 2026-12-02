/**
 * @file    BpxSTLLog.cpp
 * @brief   `BpxSTLLog` 实现
 */
#include "BpxSTLLog.h"

#include <sstream>
#include "BpxNs.h"

namespace BpxNsIo
{

namespace
{
const char* LevelName(BpxSTLLogLevel level) noexcept
{
    switch (level)
    {
    case BpxSTLLogLevel::Info: return "info";
    case BpxSTLLogLevel::Warning: return "warning";
    case BpxSTLLogLevel::Error: return "error";
    }
    return "unknown";
}
}  // namespace

void BpxSTLLog::Clear()
{
    m_Entries.clear();
}

void BpxSTLLog::Add(BpxSTLLogLevel level, const std::string& message, std::size_t offset)
{
    BpxSTLLogEntry entry;
    entry.Level = level;
    entry.Offset = offset;
    entry.Message = message;
    m_Entries.push_back(std::move(entry));
}

void BpxSTLLog::Info(const std::string& message, std::size_t offset)
{
    Add(BpxSTLLogLevel::Info, message, offset);
}

void BpxSTLLog::Warning(const std::string& message, std::size_t offset)
{
    Add(BpxSTLLogLevel::Warning, message, offset);
}

void BpxSTLLog::Error(const std::string& message, std::size_t offset)
{
    Add(BpxSTLLogLevel::Error, message, offset);
}

bool BpxSTLLog::HasErrors() const noexcept
{
    for (const BpxSTLLogEntry& entry : m_Entries)
    {
        if (entry.Level == BpxSTLLogLevel::Error)
            return true;
    }

    return false;
}

bool BpxSTLLog::HasWarnings() const noexcept
{
    for (const BpxSTLLogEntry& entry : m_Entries)
    {
        if (entry.Level == BpxSTLLogLevel::Warning)
            return true;
    }

    return false;
}

const std::vector<BpxSTLLogEntry>& BpxSTLLog::Entries() const noexcept
{
    return m_Entries;
}

std::string BpxSTLLog::ToString() const
{
    std::ostringstream text;

    for (const BpxSTLLogEntry& entry : m_Entries)
    {
        text << "[" << LevelName(entry.Level) << "] ";
        if (entry.Offset != 0)
            text << "@" << entry.Offset << " ";
        text << entry.Message << "\n";
    }

    return text.str();
}
}  // namespace BpxNsIo

