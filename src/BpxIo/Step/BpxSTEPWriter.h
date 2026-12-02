/**
 * @file    BpxSTEPWriter.h
 * @brief   STEP 文件写出器
 * @ingroup BpxIo
 */
#ifndef BPX_IO_STEP_WRITER_H_INCLUDED
#define BPX_IO_STEP_WRITER_H_INCLUDED

#include "BpxResult.h"
#include "BpxShape.h"
#include "BpxSTEPLog.h"
#include "BpxSTEPOptions.h"

#include <string>
#include "BpxNs.h"

namespace BpxNsIo
{

class BpxSTEPWriter
{
public:
    explicit BpxSTEPWriter(BpxSTEPWriterOptions options = BpxSTEPWriterOptions());

    BpxResult<bool> WriteFile(const std::string& path, const BpxShape& shape);
    BpxResult<std::string> WriteString(const BpxShape& shape);

    const BpxSTEPLog& Log() const noexcept;
    const BpxSTEPWriterOptions& Options() const noexcept;

private:
    BpxSTEPWriterOptions m_Options;
    BpxSTEPLog m_Log;
};

}  // namespace BpxNsIo
#endif // BPX_IO_STEP_WRITER_H_INCLUDED
