#include "BpxSTEPTokenizer.h"

#include "BpxSTEPException.h"

#include <cctype>
#include <cerrno>
#include <cstdlib>
#include <utility>
#include "BpxNs.h"

namespace BpxNsIo
{

BpxSTEPTokenizer::BpxSTEPTokenizer(std::string text)
    : m_Text(std::move(text))
{
    if (m_Text.size() >= 3 && static_cast<unsigned char>(m_Text[0]) == 0xEF &&
        static_cast<unsigned char>(m_Text[1]) == 0xBB &&
        static_cast<unsigned char>(m_Text[2]) == 0xBF)
    {
        m_Text.erase(0, 3);
    }
}

bool BpxSTEPTokenizer::AtEnd() const noexcept
{
    return m_Position >= m_Text.size();
}

char BpxSTEPTokenizer::Peek(std::size_t offset) const noexcept
{
    const std::size_t position = m_Position + offset;
    return position < m_Text.size() ? m_Text[position] : '\0';
}

char BpxSTEPTokenizer::Advance()
{
    const char value = m_Text[m_Position++];
    if (value == '\n')
    {
        ++m_Line;
        m_Column = 1;
    }
    else
    {
        ++m_Column;
    }
    return value;
}

void BpxSTEPTokenizer::SkipWhitespaceAndComments()
{
    while (!AtEnd())
    {
        const char value = Peek();
        if (value == ' ' || value == '\t' || value == '\r' || value == '\n' ||
            value == '\f' || value == '\v')
        {
            Advance();
            continue;
        }
        if (value == '/' && Peek(1) == '*')
        {
            const std::size_t line = m_Line;
            const std::size_t column = m_Column;
            Advance();
            Advance();
            bool closed = false;
            while (!AtEnd())
            {
                if (Peek() == '*' && Peek(1) == '/')
                {
                    Advance();
                    Advance();
                    closed = true;
                    break;
                }
                Advance();
            }
            if (!closed)
            {
                throw BpxSTEPException("unterminated comment", line, column, 0);
            }
            continue;
        }
        break;
    }
}

BpxSTEPToken BpxSTEPTokenizer::ReadIdentifier()
{
    BpxSTEPToken token;
    token.Type = BpxSTEPTokenType::Identifier;
    token.Line = m_Line;
    token.Column = m_Column;
    while (!AtEnd())
    {
        const char value = Peek();
        if (std::isalnum(static_cast<unsigned char>(value)) || value == '_' || value == '-')
        {
            token.Text.push_back(Advance());
        }
        else
        {
            break;
        }
    }
    return token;
}

BpxSTEPToken BpxSTEPTokenizer::ReadNumber()
{
    BpxSTEPToken token;
    token.Type = BpxSTEPTokenType::Integer;
    token.Line = m_Line;
    token.Column = m_Column;

    if (Peek() == '+' || Peek() == '-')
    {
        token.Text.push_back(Advance());
    }
    while (std::isdigit(static_cast<unsigned char>(Peek())))
    {
        token.Text.push_back(Advance());
    }
    if (Peek() == '.')
    {
        token.Type = BpxSTEPTokenType::Real;
        token.Text.push_back(Advance());
        while (std::isdigit(static_cast<unsigned char>(Peek())))
        {
            token.Text.push_back(Advance());
        }
    }
    if (Peek() == 'E' || Peek() == 'e')
    {
        token.Type = BpxSTEPTokenType::Real;
        token.Text.push_back(Advance());
        if (Peek() == '+' || Peek() == '-')
        {
            token.Text.push_back(Advance());
        }
        while (std::isdigit(static_cast<unsigned char>(Peek())))
        {
            token.Text.push_back(Advance());
        }
    }

    if (token.Type == BpxSTEPTokenType::Integer)
    {
        token.IntegerValue = std::strtoll(token.Text.c_str(), nullptr, 10);
        token.RealValue = static_cast<double>(token.IntegerValue);
    }
    else
    {
        token.RealValue = std::strtod(token.Text.c_str(), nullptr);
        token.IntegerValue = static_cast<long long>(token.RealValue);
    }
    return token;
}

BpxSTEPToken BpxSTEPTokenizer::ReadString()
{
    BpxSTEPToken token;
    token.Type = BpxSTEPTokenType::String;
    token.Line = m_Line;
    token.Column = m_Column;
    Advance(); // opening quote
    while (!AtEnd())
    {
        if (Peek() == '\'')
        {
            if (Peek(1) == '\'')
            {
                Advance();
                Advance();
                token.Text.push_back('\'');
                continue;
            }
            Advance();
            return token;
        }
        token.Text.push_back(Advance());
    }
    throw BpxSTEPException("unterminated string", token.Line, token.Column, 0);
}

BpxSTEPToken BpxSTEPTokenizer::ReadBinary()
{
    BpxSTEPToken token;
    token.Type = BpxSTEPTokenType::Binary;
    token.Line = m_Line;
    token.Column = m_Column;
    Advance(); // opening double quote
    while (!AtEnd())
    {
        if (Peek() == '"')
        {
            Advance();
            return token;
        }
        token.Text.push_back(Advance());
    }
    throw BpxSTEPException("unterminated binary literal", token.Line, token.Column, 0);
}

BpxSTEPToken BpxSTEPTokenizer::ReadEnumeration()
{
    BpxSTEPToken token;
    token.Type = BpxSTEPTokenType::Enumeration;
    token.Line = m_Line;
    token.Column = m_Column;
    Advance(); // opening dot
    while (!AtEnd() && Peek() != '.')
    {
        token.Text.push_back(Advance());
    }
    if (AtEnd() || Peek() != '.')
    {
        throw BpxSTEPException("unterminated enumeration", token.Line, token.Column, 0);
    }
    Advance();
    if (token.Text.empty())
    {
        throw BpxSTEPException("empty enumeration", token.Line, token.Column, 0);
    }
    return token;
}

BpxSTEPToken BpxSTEPTokenizer::ReadReference()
{
    BpxSTEPToken token;
    token.Type = BpxSTEPTokenType::Reference;
    token.Line = m_Line;
    token.Column = m_Column;
    Advance(); // '#'
    while (std::isdigit(static_cast<unsigned char>(Peek())))
    {
        token.Text.push_back(Advance());
    }
    if (token.Text.empty())
    {
        throw BpxSTEPException("invalid reference", token.Line, token.Column, 0);
    }
    token.Reference = static_cast<BpxId>(std::strtoull(token.Text.c_str(), nullptr, 10));
    return token;
}

std::vector<BpxSTEPToken> BpxSTEPTokenizer::Tokenize()
{
    std::vector<BpxSTEPToken> tokens;
    while (true)
    {
        SkipWhitespaceAndComments();
        if (AtEnd())
        {
            BpxSTEPToken end;
            end.Type = BpxSTEPTokenType::End;
            end.Line = m_Line;
            end.Column = m_Column;
            tokens.push_back(end);
            return tokens;
        }

        const char value = Peek();
        if (value == '#')
        {
            tokens.push_back(ReadReference());
        }
        else if (value == '\'')
        {
            tokens.push_back(ReadString());
        }
        else if (value == '"')
        {
            tokens.push_back(ReadBinary());
        }
        else if (value == '.' && std::isdigit(static_cast<unsigned char>(Peek(1))))
        {
            tokens.push_back(ReadNumber());
        }
        else if (value == '.')
        {
            tokens.push_back(ReadEnumeration());
        }
        else if (std::isdigit(static_cast<unsigned char>(value)) ||
                 ((value == '+' || value == '-') &&
                  std::isdigit(static_cast<unsigned char>(Peek(1)))))
        {
            tokens.push_back(ReadNumber());
        }
        else if (std::isalpha(static_cast<unsigned char>(value)) || value == '_')
        {
            tokens.push_back(ReadIdentifier());
        }
        else
        {
            BpxSTEPToken token;
            token.Line = m_Line;
            token.Column = m_Column;
            switch (value)
            {
            case '(': token.Type = BpxSTEPTokenType::LeftParen; break;
            case ')': token.Type = BpxSTEPTokenType::RightParen; break;
            case ',': token.Type = BpxSTEPTokenType::Comma; break;
            case ';': token.Type = BpxSTEPTokenType::Semicolon; break;
            case '=': token.Type = BpxSTEPTokenType::Equals; break;
            case '*': token.Type = BpxSTEPTokenType::Asterisk; break;
            case '$': token.Type = BpxSTEPTokenType::Dollar; break;
            case '+': token.Type = BpxSTEPTokenType::Plus; break;
            case '-': token.Type = BpxSTEPTokenType::Minus; break;
            default: token.Type = BpxSTEPTokenType::Unknown; break;
            }
            token.Text.push_back(Advance());
            tokens.push_back(token);
        }
    }
}
}  // namespace BpxNsIo

