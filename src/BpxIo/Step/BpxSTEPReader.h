/**
 * @file    BpxSTEPReader.h
 * @brief   STEP 文件读取器
 * @ingroup BpxIo
 */
#ifndef BPX_IO_STEP_READER_H_INCLUDED
#define BPX_IO_STEP_READER_H_INCLUDED

#include "BpxResult.h"
#include "BpxShape.h"
#include "BpxSTEPLog.h"
#include "BpxSTEPOptions.h"

#include <string>
#include "BpxNs.h"

namespace BpxNsIo
{

class BpxSTEPReader
{
public:
    explicit BpxSTEPReader(BpxSTEPReaderOptions options = BpxSTEPReaderOptions());

    BpxResult<BpxShape> ReadFile(const std::string& path);
    BpxResult<BpxShape> ReadString(const std::string& text);

    const BpxSTEPLog& Log() const noexcept;
    const BpxSTEPReaderOptions& Options() const noexcept;

private:
    BpxSTEPReaderOptions m_Options;
    BpxSTEPLog m_Log;
};

}  // namespace BpxNsIo
#endif // BPX_IO_STEP_READER_H_INCLUDED
