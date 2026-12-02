/**
 * @file    BpxBPXStream.h
 * @brief   BPX 二进制格式的定长字节编解码（小端、显式长度、越界检查）
 * @ingroup BpxIo
 */
#ifndef BPX_IO_BPX_STREAM_H_INCLUDED
#define BPX_IO_BPX_STREAM_H_INCLUDED

#include "BpxPoint3d.h"
#include "BpxVector3d.h"

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
#include "BpxNs.h"

namespace BpxNsIo
{

class BpxBPXByteWriter
{
public:
    void U8(std::uint8_t value)
    {
        m_Data.push_back(value);
    }

    void U16(std::uint16_t value)
    {
        for (std::uint32_t shift = 0; shift < 16; shift += 8)
        {
            U8(static_cast<std::uint8_t>((value >> shift) & 0xFFu));
        }
    }

    void U32(std::uint32_t value)
    {
        for (std::uint32_t shift = 0; shift < 32; shift += 8)
        {
            U8(static_cast<std::uint8_t>((value >> shift) & 0xFFu));
        }
    }

    void U64(std::uint64_t value)
    {
        for (std::uint32_t shift = 0; shift < 64; shift += 8)
        {
            U8(static_cast<std::uint8_t>((value >> shift) & 0xFFu));
        }
    }

    void F64(double value)
    {
        std::uint64_t bits = 0;
        static_assert(sizeof(bits) == sizeof(value), "double must be 64-bit");
        std::memcpy(&bits, &value, sizeof(bits));
        U64(bits);
    }

    void Point(const BpxPoint3d& point)
    {
        F64(point.X());
        F64(point.Y());
        F64(point.Z());
    }

    void Vector(const BpxVector3d& vector)
    {
        F64(vector.X());
        F64(vector.Y());
        F64(vector.Z());
    }

    void String(const std::string& value)
    {
        if (value.size() > 0xFFFFFFFFu)
        {
            throw std::length_error("BpxBPX: string is too long");
        }

        U32(static_cast<std::uint32_t>(value.size()));
        Append(
            reinterpret_cast<const std::uint8_t*>(value.data()),
            value.size());
    }

    void Bytes(const std::vector<std::uint8_t>& bytes)
    {
        Append(bytes.data(), bytes.size());
    }

    void Append(const std::uint8_t* data, std::size_t size)
    {
        if (size == 0)
        {
            return;
        }

        const std::size_t oldSize = m_Data.size();
        m_Data.resize(oldSize + size);
        std::memcpy(m_Data.data() + oldSize, data, size);
    }

    void Append(const std::vector<std::uint8_t>& bytes)
    {
        Append(bytes.data(), bytes.size());
    }

    std::size_t Size() const noexcept
    {
        return m_Data.size();
    }

    const std::vector<std::uint8_t>& Data() const noexcept
    {
        return m_Data;
    }

    std::vector<std::uint8_t>& Data() noexcept
    {
        return m_Data;
    }

private:
    std::vector<std::uint8_t> m_Data;
};

class BpxBPXByteReader
{
public:
    BpxBPXByteReader(const std::uint8_t* data, std::size_t size) noexcept
        : m_Data(data)
        , m_Size(size)
    {
    }

    bool Ok() const noexcept
    {
        return m_Error.empty();
    }

    const std::string& Error() const noexcept
    {
        return m_Error;
    }

    std::size_t Position() const noexcept
    {
        return m_Position;
    }

    std::size_t Remaining() const noexcept
    {
        return m_Position <= m_Size ? m_Size - m_Position : 0;
    }

    bool U8(std::uint8_t& value)
    {
        if (!Require(1))
        {
            return false;
        }
        value = m_Data[m_Position];
        ++m_Position;
        return true;
    }

    bool U16(std::uint16_t& value)
    {
        value = 0;
        for (std::uint32_t shift = 0; shift < 16; shift += 8)
        {
            std::uint8_t byte = 0;
            if (!U8(byte))
            {
                return false;
            }
            value |= static_cast<std::uint16_t>(byte) << shift;
        }
        return true;
    }

    bool U32(std::uint32_t& value)
    {
        value = 0;
        for (std::uint32_t shift = 0; shift < 32; shift += 8)
        {
            std::uint8_t byte = 0;
            if (!U8(byte))
            {
                return false;
            }
            value |= static_cast<std::uint32_t>(byte) << shift;
        }
        return true;
    }

    bool U64(std::uint64_t& value)
    {
        value = 0;
        for (std::uint32_t shift = 0; shift < 64; shift += 8)
        {
            std::uint8_t byte = 0;
            if (!U8(byte))
            {
                return false;
            }
            value |= static_cast<std::uint64_t>(byte) << shift;
        }
        return true;
    }

    bool F64(double& value)
    {
        std::uint64_t bits = 0;
        if (!U64(bits))
        {
            return false;
        }
        std::memcpy(&value, &bits, sizeof(value));
        return true;
    }

    bool Point(BpxPoint3d& point)
    {
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
        if (!F64(x) || !F64(y) || !F64(z))
        {
            return false;
        }
        point = BpxPoint3d(x, y, z);
        return true;
    }

    bool Vector(BpxVector3d& vector)
    {
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
        if (!F64(x) || !F64(y) || !F64(z))
        {
            return false;
        }
        vector = BpxVector3d(x, y, z);
        return true;
    }

    bool String(std::string& value)
    {
        std::uint32_t length = 0;
        if (!U32(length))
        {
            return false;
        }

        if (!Require(length))
        {
            return false;
        }

        value.assign(
            reinterpret_cast<const char*>(m_Data + m_Position),
            static_cast<std::size_t>(length));
        m_Position += static_cast<std::size_t>(length);
        return true;
    }

    bool Bytes(std::vector<std::uint8_t>& bytes, std::uint32_t length)
    {
        if (!Require(length))
        {
            return false;
        }

        bytes.assign(
            m_Data + m_Position,
            m_Data + m_Position + static_cast<std::size_t>(length));
        m_Position += static_cast<std::size_t>(length);
        return true;
    }

    bool Skip(std::size_t size)
    {
        if (!Require(size))
        {
            return false;
        }
        m_Position += size;
        return true;
    }

private:
    bool Require(std::size_t size)
    {
        if (m_Error.empty() && size <= Remaining())
        {
            return true;
        }

        if (m_Error.empty())
        {
            m_Error = "unexpected end of record";
        }
        return false;
    }

private:
    const std::uint8_t* m_Data = nullptr;
    std::size_t m_Size = 0;
    std::size_t m_Position = 0;
    std::string m_Error;
};

}  // namespace BpxNsIo
#endif // BPX_IO_BPX_STREAM_H_INCLUDED
