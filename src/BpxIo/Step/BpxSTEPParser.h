/**
 * @file    BpxSTEPParser.h
 * @brief   STEP Part 21 语法分析器
 * @ingroup BpxIo
 */
#ifndef BPX_IO_STEP_PARSER_H_INCLUDED
#define BPX_IO_STEP_PARSER_H_INCLUDED

#include "BpxSTEPContext.h"
#include "BpxSTEPToken.h"

#include <string>
#include <vector>
#include "BpxNs.h"

namespace BpxNsIo
{

class BpxSTEPParser
{
public:
    explicit BpxSTEPParser(std::string text);

    BpxSTEPContext Parse();

private:
    const BpxSTEPToken& Current() const;
    const BpxSTEPToken& Peek(std::size_t offset = 1) const;
    bool Match(BpxSTEPTokenType type);
    const BpxSTEPToken& Expect(BpxSTEPTokenType type, const char* what);
    void Advance();

    void ParseHeader(BpxSTEPContext& context);
    void ParseData(BpxSTEPContext& context);
    std::vector<BpxSTEPValue> ParseValueList(bool allowEmpty);
    BpxSTEPValue ParseValue();
    BpxSTEPEntity ParseEntity();
    std::vector<BpxSTEPValue> ParseComponents();

private:
    std::vector<BpxSTEPToken> m_Tokens;
    std::size_t m_Position = 0;
};

}  // namespace BpxNsIo
#endif // BPX_IO_STEP_PARSER_H_INCLUDED
