#include "BpxSTEPUtil.h"

#include <algorithm>
#include <cmath>
#include <ctime>
#include <iomanip>
#include <locale>
#include <sstream>
#include "BpxNs.h"

namespace BpxNsIo
{

    std::string Trim(const std::string& text)
    {
        const auto begin = text.find_first_not_of(" \t\r\n");
        if (begin == std::string::npos)
        {
            return std::string();
        }
        const auto end = text.find_last_not_of(" \t\r\n");
        return text.substr(begin, end - begin + 1);
    }

    std::string ToUpper(const std::string& text)
    {
        std::string result = text;
        std::transform(result.begin(), result.end(), result.begin(),
            [](unsigned char value) { return static_cast<char>(std::toupper(value)); });
        return result;
    }

    std::string ToLower(const std::string& text)
    {
        std::string result = text;
        std::transform(result.begin(), result.end(), result.begin(),
            [](unsigned char value) { return static_cast<char>(std::tolower(value)); });
        return result;
    }

    std::string UnescapeString(const std::string& text)
    {
        std::string result;
        result.reserve(text.size());
        for (std::size_t index = 0; index < text.size(); ++index)
        {
            if (text[index] == '\'' && index + 1 < text.size() && text[index + 1] == '\'')
            {
                result.push_back('\'');
                ++index;
                continue;
            }
            result.push_back(text[index]);
        }
        return result;
    }

    std::string EscapeString(const std::string& text)
    {
        std::string result;
        result.reserve(text.size());
        for (char value : text)
        {
            if (value == '\'')
            {
                result += "''";
            }
            else
            {
                result.push_back(value);
            }
        }
        return result;
    }

    std::string FormatReal(double value)
    {
        if (!std::isfinite(value))
        {
            return "0.";
        }
        std::ostringstream stream;
        stream.imbue(std::locale::classic());
        stream << std::setprecision(17) << value;
        std::string result = stream.str();
        if (result.find_first_of(".Ee") == std::string::npos)
        {
            result += ".";
        }
        return result;
    }

    std::string FormatBool(bool value)
    {
        return value ? ".T." : ".F.";
    }

    std::string FormatString(const std::string& value)
    {
        return "'" + EscapeString(value) + "'";
    }

    std::string TimestampNow()
    {
        std::time_t now = std::time(nullptr);
        std::tm local = *std::localtime(&now);
        std::ostringstream stream;
        stream << std::put_time(&local, "%Y-%m-%dT%H:%M:%S");
        return stream.str();
    }
}  // namespace BpxNsIo

