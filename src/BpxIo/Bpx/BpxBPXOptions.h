/**
 * @file    BpxBPXOptions.h
 * @brief   BPX 原生格式读写选项
 * @ingroup BpxIo
 */
#ifndef BPX_IO_BPX_OPTIONS_H_INCLUDED
#define BPX_IO_BPX_OPTIONS_H_INCLUDED

#include <cstddef>
#include <string>
#include "BpxNs.h"

namespace BpxNsIo
{

struct BpxBPXWriterOptions
{
    /// 写入 Meta 段的模型名
    std::string ModelName = "BpxModel";

    /// 写入 Meta 段的作者
    std::string Author = "librepx";

    /// 写入 Meta 段的应用名
    std::string Application = "librepx";

    /// 是否在文件头记录载荷的 64 位 FNV-1a 校验和
    bool WriteChecksum = true;
};

struct BpxBPXReaderOptions
{
    /// 是否校验文件头中的载荷校验和
    bool ValidateChecksum = true;

    /// 读取后是否对根壳/根体的外壳重建邻接索引
    bool RebuildIndex = true;

    /// 单段记录数上限，防止损坏文件触发过量分配
    std::size_t MaxRecordCount = 10000000;
};

}  // namespace BpxNsIo
#endif // BPX_IO_BPX_OPTIONS_H_INCLUDED
