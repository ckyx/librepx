#include "BpxSTEPLog.h"

#include <sstream>
#include "BpxNs.h"

namespace BpxNsIo
{

void BpxSTEPLog::Clear()
{
    m_Entries.clear();
}

void BpxSTEPLog::Add(BpxSTEPLogLevel level,
                     const std::string& message,
                     std::size_t line,
                     BpxId entityId)
{
    BpxSTEPLogEntry entry;
    entry.Level = level;
    entry.Message = message;
    entry.Line = line;
    entry.EntityId = entityId;
    m_Entries.push_back(entry);
}

void BpxSTEPLog::Info(const std::string& message, std::size_t line, BpxId entityId)
{
    Add(BpxSTEPLogLevel::Info, message, line, entityId);
}

void BpxSTEPLog::Warning(const std::string& message, std::size_t line, BpxId entityId)
{
    Add(BpxSTEPLogLevel::Warning, message, line, entityId);
}

void BpxSTEPLog::Error(const std::string& message, std::size_t line, BpxId entityId)
{
    Add(BpxSTEPLogLevel::Error, message, line, entityId);
}

bool BpxSTEPLog::HasErrors() const noexcept
{
    for (const BpxSTEPLogEntry& entry : m_Entries)
    {
        if (entry.Level == BpxSTEPLogLevel::Error)
        {
            return true;
        }
    }
    return false;
}

bool BpxSTEPLog::HasWarnings() const noexcept
{
    for (const BpxSTEPLogEntry& entry : m_Entries)
    {
        if (entry.Level == BpxSTEPLogLevel::Warning)
        {
            return true;
        }
    }
    return false;
}

const std::vector<BpxSTEPLogEntry>& BpxSTEPLog::Entries() const noexcept
{
    return m_Entries;
}

std::string BpxSTEPLog::ToString() const
{
    std::ostringstream stream;
    for (const BpxSTEPLogEntry& entry : m_Entries)
    {
        switch (entry.Level)
        {
        case BpxSTEPLogLevel::Info: stream << "[info] "; break;
        case BpxSTEPLogLevel::Warning: stream << "[warning] "; break;
        case BpxSTEPLogLevel::Error: stream << "[error] "; break;
        }
        if (entry.Line != 0)
        {
            stream << "line " << entry.Line << ": ";
        }
        if (entry.EntityId != 0)
        {
            stream << "#" << entry.EntityId << ": ";
        }
        stream << entry.Message << '\n';
    }
    return stream.str();
}
}  // namespace BpxNsIo

