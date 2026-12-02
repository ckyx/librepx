//==============================================================================
// BpxIoVersion.h
//
// 交换模块的版本标识。文件交换目前是占位实现，先用一个版本入口把 bpx.io
// 目标立起来，后续接入 STEP 读写时在同一目标里继续补源文件。
//==============================================================================
#ifndef BPX_IO_IOVERSION_H_INCLUDED
#define BPX_IO_IOVERSION_H_INCLUDED
#include "BpxNs.h"

namespace BpxNsIo
{

    //--------------------------------------------------------------------------
    // BpxIoVersion
    //   交换模块的静态版本信息，不持有任何状态。
    //--------------------------------------------------------------------------
    class BpxIoVersion
    {
    public:
        // 模块标识，固定返回 bpx.io
        static const char* Name();

        // 版本号，形如 0.1.0，取自工程版本
        static const char* Text();
    };

}  // namespace BpxNsIo
#endif
