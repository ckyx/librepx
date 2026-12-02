//==============================================================================
// BpxIoVersion.cpp
//
// 版本号的唯一出处。工程版本由 CMake 注入，避免代码与 CMake 各写一份。
//==============================================================================
#include "BpxIoVersion.h"
#include "BpxNs.h"

namespace BpxNsIo
{

    const char* BpxIoVersion::Name()
    {
        return "bpx.io";
    }

    const char* BpxIoVersion::Text()
    {
        return "0.1.0";
    }
}  // namespace BpxNsIo

