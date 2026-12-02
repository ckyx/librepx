/**
 * @file    BpxBPXReader.h
 * @brief   BPX 原生 B-Rep 文件读取器
 * @ingroup BpxIo
 */
#ifndef BPX_IO_BPX_READER_H_INCLUDED
#define BPX_IO_BPX_READER_H_INCLUDED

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

class BpxBPXReader
{
public:
    explicit BpxBPXReader(
        BpxBPXReaderOptions options = BpxBPXReaderOptions());

    BpxResult<BpxShape> ReadFile(const std::string& path);
    BpxResult<BpxShape> ReadBytes(
        const std::vector<std::uint8_t>& bytes);

    const BpxBPXLog& Log() const noexcept;
    const BpxBPXReaderOptions& Options() const noexcept;

private:
    BpxBPXReaderOptions m_Options;
    BpxBPXLog m_Log;
};

}  // namespace BpxNsIo
#endif // BPX_IO_BPX_READER_H_INCLUDED
