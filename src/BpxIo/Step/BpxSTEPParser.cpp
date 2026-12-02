#include "BpxSTEPParser.h"

#include "BpxSTEPException.h"
#include "BpxSTEPTokenizer.h"
#include "BpxSTEPUtil.h"

#include <utility>
#include "BpxNs.h"

namespace BpxNsIo
{

namespace
{
    std::string FirstString(const BpxSTEPValue& value)
    {
        if (value.Kind() == BpxSTEPValueKind::String)
        {
            return value.Text();
        }
        if (value.IsList())
        {
            for (const BpxSTEPValue& child : value.Values())
            {
                const std::string text = FirstString(child);
                if (!text.empty())
                {
                    return text;
                }
            }
        }
        return std::string();
    }
}

BpxSTEPParser::BpxSTEPParser(std::string text)
{
    BpxSTEPTokenizer tokenizer(std::move(text));
    m_Tokens = tokenizer.Tokenize();
}

const BpxSTEPToken& BpxSTEPParser::Current() const
{
    return m_Tokens[m_Position];
}

const BpxSTEPToken& BpxSTEPParser::Peek(std::size_t offset) const
{
    const std::size_t index = m_Position + offset;
    return index < m_Tokens.size() ? m_Tokens[index] : m_Tokens.back();
}

bool BpxSTEPParser::Match(BpxSTEPTokenType type)
{
    if (Current().Type == type)
    {
        Advance();
        return true;
    }
    return false;
}

const BpxSTEPToken& BpxSTEPParser::Expect(BpxSTEPTokenType type, const char* what)
{
    if (Current().Type != type)
    {
        throw BpxSTEPException(std::string("expected ") + what,
                               Current().Line, Current().Column, 0);
    }
    const BpxSTEPToken& token = Current();
    Advance();
    return token;
}

void BpxSTEPParser::Advance()
{
    if (m_Position + 1 < m_Tokens.size())
    {
        ++m_Position;
    }
}

BpxSTEPContext BpxSTEPParser::Parse()
{
    BpxSTEPContext context;
    if (Current().Type == BpxSTEPTokenType::Identifier &&
        Current().Text == "ISO-10303-21")
    {
        Advance();
    }
    Expect(BpxSTEPTokenType::Semicolon, "';' after ISO-10303-21");

    while (Current().Type != BpxSTEPTokenType::End)
    {
        if (Current().Type == BpxSTEPTokenType::Identifier &&
            BpxNsIo::ToUpper(Current().Text) == "HEADER")
        {
            Advance();
            Expect(BpxSTEPTokenType::Semicolon, "';' after HEADER");
            ParseHeader(context);
            continue;
        }
        if (Current().Type == BpxSTEPTokenType::Identifier &&
            BpxNsIo::ToUpper(Current().Text) == "DATA")
        {
            Advance();
            Expect(BpxSTEPTokenType::Semicolon, "';' after DATA");
            ParseData(context);
            continue;
        }
        if (Current().Type == BpxSTEPTokenType::Identifier &&
            BpxNsIo::ToUpper(Current().Text) == "ENDSEC")
        {
            Advance();
            Match(BpxSTEPTokenType::Semicolon);
            continue;
        }
        // 未知顶层记录：跳过到分号，保证部分文件仍可读
        while (Current().Type != BpxSTEPTokenType::End &&
               Current().Type != BpxSTEPTokenType::Semicolon)
        {
            Advance();
        }
        Match(BpxSTEPTokenType::Semicolon);
    }
    return context;
}

void BpxSTEPParser::ParseHeader(BpxSTEPContext& context)
{
    while (Current().Type == BpxSTEPTokenType::Identifier &&
           BpxNsIo::ToUpper(Current().Text) != "ENDSEC")
    {
        const std::string record = BpxNsIo::ToUpper(Current().Text);
        Advance();
        const std::vector<BpxSTEPValue> args = ParseValueList(true);
        Match(BpxSTEPTokenType::Comma);
        Match(BpxSTEPTokenType::Semicolon);

        if (record == "FILE_NAME" && !args.empty())
        {
            context.SetFileName(args[0].AsString());
        }
        else if (record == "FILE_SCHEMA")
        {
            for (const BpxSTEPValue& arg : args)
            {
                const std::string schema = FirstString(arg);
                if (!schema.empty())
                {
                    context.SetSchema(schema);
                    break;
                }
            }
        }
        else if (record == "FILE_DESCRIPTION" && !args.empty())
        {
            context.SetDescription(FirstString(args[0]));
        }
    }
    if (Current().Type == BpxSTEPTokenType::Identifier &&
        BpxNsIo::ToUpper(Current().Text) == "ENDSEC")
    {
        Advance();
        Match(BpxSTEPTokenType::Semicolon);
    }
}

void BpxSTEPParser::ParseData(BpxSTEPContext& context)
{
    while (Current().Type != BpxSTEPTokenType::End)
    {
        if (Current().Type == BpxSTEPTokenType::Identifier &&
            BpxNsIo::ToUpper(Current().Text) == "ENDSEC")
        {
            Advance();
            Match(BpxSTEPTokenType::Semicolon);
            return;
        }

        BpxSTEPEntity entity = ParseEntity();
        Match(BpxSTEPTokenType::Semicolon);
        if (context.HasEntity(entity.Id()))
        {
            throw BpxSTEPException("duplicate entity id",
                                   Current().Line, Current().Column, entity.Id());
        }
        context.AddEntity(entity);
    }
}

BpxSTEPEntity BpxSTEPParser::ParseEntity()
{
    const BpxSTEPToken& reference = Expect(BpxSTEPTokenType::Reference, "entity reference");
    Expect(BpxSTEPTokenType::Equals, "'=' after entity reference");

    if (Current().Type == BpxSTEPTokenType::LeftParen)
    {
        const std::vector<BpxSTEPValue> components = ParseComponents();
        return BpxSTEPEntity::MakeComplex(reference.Reference, components);
    }

    const BpxSTEPToken& type = Expect(BpxSTEPTokenType::Identifier, "entity type name");
    const std::vector<BpxSTEPValue> args = ParseValueList(true);
    return BpxSTEPEntity(reference.Reference, BpxNsIo::ToUpper(type.Text), args);
}

std::vector<BpxSTEPValue> BpxSTEPParser::ParseComponents()
{
    std::vector<BpxSTEPValue> components;
    Expect(BpxSTEPTokenType::LeftParen, "'(' to start complex entity");
    while (Current().Type != BpxSTEPTokenType::RightParen)
    {
        if (Current().Type == BpxSTEPTokenType::End)
        {
            throw BpxSTEPException("unterminated complex entity",
                                   Current().Line, Current().Column, 0);
        }
        BpxSTEPValue component = ParseValue();
        if (!component.IsTyped())
        {
            throw BpxSTEPException("complex entity component must be a typed value",
                                   Current().Line, Current().Column, 0);
        }
        components.push_back(component);
        Match(BpxSTEPTokenType::Comma);
    }
    Expect(BpxSTEPTokenType::RightParen, "')' to close complex entity");
    return components;
}

std::vector<BpxSTEPValue> BpxSTEPParser::ParseValueList(bool allowEmpty)
{
    std::vector<BpxSTEPValue> values;
    Expect(BpxSTEPTokenType::LeftParen, "'(' to start parameter list");
    if (Current().Type == BpxSTEPTokenType::RightParen)
    {
        Advance();
        if (!allowEmpty)
        {
            throw BpxSTEPException("empty parameter list",
                                   Current().Line, Current().Column, 0);
        }
        return values;
    }
    while (Current().Type != BpxSTEPTokenType::End)
    {
        values.push_back(ParseValue());
        if (Match(BpxSTEPTokenType::Comma))
        {
            continue;
        }
        break;
    }
    Expect(BpxSTEPTokenType::RightParen, "')' to close parameter list");
    return values;
}

BpxSTEPValue BpxSTEPParser::ParseValue()
{
    const BpxSTEPToken& token = Current();
    switch (token.Type)
    {
    case BpxSTEPTokenType::Integer:
        Advance();
        return BpxSTEPValue::MakeInteger(token.IntegerValue);
    case BpxSTEPTokenType::Real:
        Advance();
        return BpxSTEPValue::MakeReal(token.RealValue);
    case BpxSTEPTokenType::String:
        Advance();
        return BpxSTEPValue::MakeString(token.Text);
    case BpxSTEPTokenType::Binary:
        Advance();
        return BpxSTEPValue::MakeBinary(token.Text);
    case BpxSTEPTokenType::Enumeration:
        Advance();
        return BpxSTEPValue::MakeEnumeration(token.Text);
    case BpxSTEPTokenType::Reference:
        Advance();
        return BpxSTEPValue::MakeReference(token.Reference);
    case BpxSTEPTokenType::Dollar:
        Advance();
        return BpxSTEPValue::MakeNull();
    case BpxSTEPTokenType::Asterisk:
        Advance();
        return BpxSTEPValue::MakeDerived();
    case BpxSTEPTokenType::LeftParen:
        return BpxSTEPValue::MakeList(ParseValueList(true));
    case BpxSTEPTokenType::Plus:
    case BpxSTEPTokenType::Minus:
    {
        const bool negative = token.Type == BpxSTEPTokenType::Minus;
        Advance();
        if (Current().Type != BpxSTEPTokenType::Integer &&
            Current().Type != BpxSTEPTokenType::Real)
        {
            throw BpxSTEPException("sign must be followed by a number",
                                   token.Line, token.Column, 0);
        }
        BpxSTEPValue number = ParseValue();
        return BpxSTEPValue::MakeReal(negative ? -number.AsReal() : number.AsReal());
    }
    case BpxSTEPTokenType::Identifier:
    {
        Advance();
        const std::vector<BpxSTEPValue> args = ParseValueList(true);
        return BpxSTEPValue::MakeTyped(BpxNsIo::ToUpper(token.Text), args);
    }
    default:
        throw BpxSTEPException("unexpected token in parameter list",
                               token.Line, token.Column, 0);
    }
}
}  // namespace BpxNsIo

