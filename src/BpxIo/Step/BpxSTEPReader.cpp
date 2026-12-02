#include "BpxSTEPReader.h"

#include "BpxSTEPException.h"
#include "BpxSTEPMapping.h"
#include "BpxSTEPParser.h"

#include <fstream>
#include <sstream>
#include "BpxNs.h"

namespace BpxNsIo
{

BpxSTEPReader::BpxSTEPReader(BpxSTEPReaderOptions options)
    : m_Options(options)
{
}

BpxResult<BpxShape> BpxSTEPReader::ReadFile(const std::string& path)
{
    m_Log.Clear();
    std::ifstream stream(path, std::ios::binary);
    if (!stream)
    {
        m_Log.Error("cannot open STEP file: " + path);
        return BpxFail<BpxShape>(BpxStatus::NotFound);
    }
    std::ostringstream buffer;
    buffer << stream.rdbuf();
    return ReadString(buffer.str());
}

BpxResult<BpxShape> BpxSTEPReader::ReadString(const std::string& text)
{
    m_Log.Clear();
    try
    {
        // 去掉 UTF-8 BOM，避免它被当作 ISO-10303-21 的第一个标识符
        const std::size_t offset =
            text.size() >= 3 && static_cast<unsigned char>(text[0]) == 0xEF &&
                    static_cast<unsigned char>(text[1]) == 0xBB &&
                    static_cast<unsigned char>(text[2]) == 0xBF
                ? 3
                : 0;
        BpxSTEPParser parser(text.substr(offset));
        BpxSTEPContext context = parser.Parse();
        if (context.Entities().empty())
        {
            m_Log.Error("STEP file has no data entities");
            return BpxFail<BpxShape>(BpxStatus::EmptyShape);
        }
        BpxSTEPMapping mapping(context, m_Options, m_Log);
        return mapping.Build();
    }
    catch (const BpxSTEPException& exception)
    {
        const std::string where = exception.Where();
        m_Log.Error(exception.what() + (where.empty() ? std::string() : " (" + where + ")"),
                    exception.Line(), exception.EntityId());
        return BpxFail<BpxShape>(BpxStatus::InvalidInput);
    }
    catch (const std::exception& exception)
    {
        m_Log.Error(std::string("unexpected STEP error: ") + exception.what());
        return BpxFail<BpxShape>(BpxStatus::InvalidInput);
    }
}

const BpxSTEPLog& BpxSTEPReader::Log() const noexcept
{
    return m_Log;
}

const BpxSTEPReaderOptions& BpxSTEPReader::Options() const noexcept
{
    return m_Options;
}
}  // namespace BpxNsIo

