/**
 * @file    BpxSTEPOptions.h
 * @brief   STEP 读写选项
 * @ingroup BpxIo
 */
#ifndef BPX_IO_STEP_OPTIONS_H_INCLUDED
#define BPX_IO_STEP_OPTIONS_H_INCLUDED

#include <string>
#include "BpxNs.h"

namespace BpxNsIo
{

struct BpxSTEPReaderOptions
{
    /// 0 表示按文件内的单位自动换算；> 0 时强制使用该缩放（文件单位 -> mm）
    double UnitScaleOverride = 0.0;
    /// 多个根形状是否包成一个 Compound 返回
    bool WrapMultipleRoots = true;
    /// 是否尝试把不闭合的面/线框也装成壳；首版保持严格
    bool AllowOpenShells = true;
    /// 是否读取并忽略颜色、装配变换（当前仅用于日志）
    bool ReadColors = false;
    bool ReadAssembly = false;
};

struct BpxSTEPWriterOptions
{
    /// "AP203" 或 "AP214"
    std::string Schema = "AP214";
    std::string ProductName = "Part";
    std::string Author = "librepx";
    std::string Organization = "librepx";
    /// 写入文件时的默认单位，当前固定 mm
    double LinearTolerance = 1.0e-7;
    /// 是否写完整产品结构（false 时仅写几何/拓扑实体）
    bool WriteProductStructure = true;
};

}  // namespace BpxNsIo
#endif // BPX_IO_STEP_OPTIONS_H_INCLUDED
