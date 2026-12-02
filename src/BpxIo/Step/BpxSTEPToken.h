/**
 * @file    BpxSTEPToken.h
 * @brief   STEP Part 21 词法单元
 * @ingroup BpxIo
 */
#ifndef BPX_IO_STEP_TOKEN_H_INCLUDED
#define BPX_IO_STEP_TOKEN_H_INCLUDED

#include "BpxCore.h"

#include <cstddef>
#include <string>
#include "BpxNs.h"

namespace BpxNsIo
{

enum class BpxSTEPTokenType
{
    End,
    Identifier,
    Integer,
    Real,
    String,
    Binary,
    Enumeration,
    Reference,
    LeftParen,
    RightParen,
    Comma,
    Semicolon,
    Equals,
    Asterisk,
    Dollar,
    Plus,
    Minus,
    Unknown
};

struct BpxSTEPToken
{
    BpxSTEPTokenType Type = BpxSTEPTokenType::End;
    std::string Text;
    BpxId Reference = 0;
    long long IntegerValue = 0;
    double RealValue = 0.0;
    std::size_t Line = 1;
    std::size_t Column = 1;
};

}  // namespace BpxNsIo
#endif // BPX_IO_STEP_TOKEN_H_INCLUDED
