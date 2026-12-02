#include "BpxBPXLog.h"

#include <sstream>
#include "BpxNs.h"

namespace BpxNsIo
{

void BpxBPXLog::Clear()
{
    m_Entries.clear();
}

void BpxBPXLog::Add(
    BpxBPXLogLevel level,
    const std::string& message,
    std::size_t offset)
{
    BpxBPXLogEntry entry;
    entry.Level = level;
    entry.Offset = offset;
    entry.Message = message;
    m_Entries.push_back(std::move(entry));
}

void BpxBPXLog::Info(const std::string& message, std::size_t offset)
{
    Add(BpxBPXLogLevel::Info, message, offset);
}

void BpxBPXLog::Warning(const std::string& message, std::size_t offset)
{
    Add(BpxBPXLogLevel::Warning, message, offset);
}

void BpxBPXLog::Error(const std::string& message, std::size_t offset)
{
    Add(BpxBPXLogLevel::Error, message, offset);
}

bool BpxBPXLog::HasErrors() const noexcept
{
    for (const BpxBPXLogEntry& entry : m_Entries)
    {
        if (entry.Level == BpxBPXLogLevel::Error)
        {
            return true;
        }
    }
    return false;
}

bool BpxBPXLog::HasWarnings() const noexcept
{
    for (const BpxBPXLogEntry& entry : m_Entries)
    {
        if (entry.Level == BpxBPXLogLevel::Warning)
        {
            return true;
        }
    }
    return false;
}

const std::vector<BpxBPXLogEntry>& BpxBPXLog::Entries() const noexcept
{
    return m_Entries;
}

std::string BpxBPXLog::ToString() const
{
    std::ostringstream text;

    for (const BpxBPXLogEntry& entry : m_Entries)
    {
        switch (entry.Level)
        {
        case BpxBPXLogLevel::Info:
            text << "[info] ";
            break;
        case BpxBPXLogLevel::Warning:
            text << "[warning] ";
            break;
        case BpxBPXLogLevel::Error:
            text << "[error] ";
            break;
        }

        if (entry.Offset != 0)
        {
            text << "offset " << entry.Offset << ": ";
        }

        text << entry.Message << '\n';
    }

    return text.str();
}
}  // namespace BpxNsIo

