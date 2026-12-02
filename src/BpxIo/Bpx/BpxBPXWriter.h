/**
 * @file    BpxBPXWriter.h
 * @brief   BPX 原生 B-Rep 文件写出器
 * @ingroup BpxIo
 */
#ifndef BPX_IO_BPX_WRITER_H_INCLUDED
#define BPX_IO_BPX_WRITER_H_INCLUDED

#include "BpxBPXLog.h"
#include "BpxBPXOptions.h"
#include "BpxResult.h"
#include "BpxShape.h"

#include <cstdint>
#include <string>
#include <vector>
#include "BpxNs.h"

namespace BpxNsIo
{

class BpxBPXWriter
{
public:
    explicit BpxBPXWriter(
        BpxBPXWriterOptions options = BpxBPXWriterOptions());

    BpxResult<bool> WriteFile(const std::string& path, const BpxShape& shape);
    BpxResult<std::vector<std::uint8_t>> WriteBytes(const BpxShape& shape);

    const BpxBPXLog& Log() const noexcept;
    const BpxBPXWriterOptions& Options() const noexcept;

private:
    BpxBPXWriterOptions m_Options;
    BpxBPXLog m_Log;
};

}  // namespace BpxNsIo
#endif // BPX_IO_BPX_WRITER_H_INCLUDED
