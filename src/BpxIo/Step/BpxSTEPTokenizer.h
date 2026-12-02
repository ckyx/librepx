/**
 * @file    BpxSTEPTokenizer.h
 * @brief   STEP Part 21 词法分析器
 * @ingroup BpxIo
 */
#ifndef BPX_IO_STEP_TOKENIZER_H_INCLUDED
#define BPX_IO_STEP_TOKENIZER_H_INCLUDED

#include "BpxSTEPToken.h"

#include <string>
#include <vector>
#include "BpxNs.h"

namespace BpxNsIo
{

class BpxSTEPTokenizer
{
public:
    explicit BpxSTEPTokenizer(std::string text);

    std::vector<BpxSTEPToken> Tokenize();

    std::size_t Line() const noexcept;
    std::size_t Column() const noexcept;

private:
    bool AtEnd() const noexcept;
    char Peek(std::size_t offset = 0) const noexcept;
    char Advance();
    void SkipWhitespaceAndComments();
    BpxSTEPToken ReadIdentifier();
    BpxSTEPToken ReadNumber();
    BpxSTEPToken ReadString();
    BpxSTEPToken ReadBinary();
    BpxSTEPToken ReadEnumeration();
    BpxSTEPToken ReadReference();

private:
    std::string m_Text;
    std::size_t m_Position = 0;
    std::size_t m_Line = 1;
    std::size_t m_Column = 1;
};

}  // namespace BpxNsIo
#endif // BPX_IO_STEP_TOKENIZER_H_INCLUDED
