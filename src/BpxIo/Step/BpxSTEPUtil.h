/**
 * @file    BpxSTEPUtil.h
 * @brief   STEP 文本格式化与通用小工具
 * @ingroup BpxIo
 */
#ifndef BPX_IO_STEP_UTIL_H_INCLUDED
#define BPX_IO_STEP_UTIL_H_INCLUDED

#include <string>

namespace BpxSTEPUtil
{
    std::string Trim(const std::string& text);
    std::string ToUpper(const std::string& text);
    std::string ToLower(const std::string& text);
    std::string UnescapeString(const std::string& text);
    std::string EscapeString(const std::string& text);
    std::string FormatReal(double value);
    std::string FormatBool(bool value);
    std::string FormatString(const std::string& value);
    std::string TimestampNow();
}

#endif // BPX_IO_STEP_UTIL_H_INCLUDED
