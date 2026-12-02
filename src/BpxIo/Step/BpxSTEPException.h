/**
 * @file    BpxSTEPException.h
 * @brief   STEP 解析/映射异常，携带行号与实体号
 * @ingroup BpxIo
 */
#ifndef BPX_IO_STEP_EXCEPTION_H_INCLUDED
#define BPX_IO_STEP_EXCEPTION_H_INCLUDED

#include "BpxCore.h"

#include <cstddef>
#include <stdexcept>
#include <string>
#include "BpxNs.h"

namespace BpxNsIo
{

class BpxSTEPException : public std::runtime_error
{
public:
    BpxSTEPException(const std::string& message,
                     std::size_t line = 0,
                     std::size_t column = 0,
                     BpxId entityId = 0)
        : std::runtime_error(message)
        , m_Line(line)
        , m_Column(column)
        , m_EntityId(entityId)
    {
    }

    std::size_t Line() const noexcept
    {
        return m_Line;
    }

    std::size_t Column() const noexcept
    {
        return m_Column;
    }

    BpxId EntityId() const noexcept
    {
        return m_EntityId;
    }

    std::string Where() const
    {
        std::string result;
        if (m_Line != 0)
        {
            result += "line " + std::to_string(m_Line);
        }
        if (m_Column != 0)
        {
            if (!result.empty())
            {
                result += ":";
            }
            result += std::to_string(m_Column);
        }
        if (m_EntityId != 0)
        {
            if (!result.empty())
            {
                result += " ";
            }
            result += "#" + std::to_string(m_EntityId);
        }
        return result;
    }

private:
    std::size_t m_Line = 0;
    std::size_t m_Column = 0;
    BpxId m_EntityId = 0;
};

}  // namespace BpxNsIo
#endif // BPX_IO_STEP_EXCEPTION_H_INCLUDED
