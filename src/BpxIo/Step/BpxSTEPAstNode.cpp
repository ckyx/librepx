#include "BpxSTEPAstNode.h"

#include <cstdlib>
#include "BpxNs.h"

namespace BpxNsIo
{

BpxSTEPValue BpxSTEPValue::MakeNull()
{
    BpxSTEPValue value;
    value.m_Kind = BpxSTEPValueKind::Null;
    return value;
}

BpxSTEPValue BpxSTEPValue::MakeDerived()
{
    BpxSTEPValue value;
    value.m_Kind = BpxSTEPValueKind::Derived;
    value.m_Text = "*";
    return value;
}

BpxSTEPValue BpxSTEPValue::MakeInteger(long long number)
{
    BpxSTEPValue value;
    value.m_Kind = BpxSTEPValueKind::Integer;
    value.m_Integer = number;
    value.m_Real = static_cast<double>(number);
    return value;
}

BpxSTEPValue BpxSTEPValue::MakeReal(double number)
{
    BpxSTEPValue value;
    value.m_Kind = BpxSTEPValueKind::Real;
    value.m_Real = number;
    return value;
}

BpxSTEPValue BpxSTEPValue::MakeString(const std::string& text)
{
    BpxSTEPValue value;
    value.m_Kind = BpxSTEPValueKind::String;
    value.m_Text = text;
    return value;
}

BpxSTEPValue BpxSTEPValue::MakeBinary(const std::string& text)
{
    BpxSTEPValue value;
    value.m_Kind = BpxSTEPValueKind::Binary;
    value.m_Text = text;
    return value;
}

BpxSTEPValue BpxSTEPValue::MakeEnumeration(const std::string& text)
{
    BpxSTEPValue value;
    value.m_Kind = BpxSTEPValueKind::Enumeration;
    value.m_Text = text;
    return value;
}

BpxSTEPValue BpxSTEPValue::MakeReference(BpxId id)
{
    BpxSTEPValue value;
    value.m_Kind = BpxSTEPValueKind::Reference;
    value.m_Reference = id;
    return value;
}

BpxSTEPValue BpxSTEPValue::MakeList(const std::vector<BpxSTEPValue>& values)
{
    BpxSTEPValue value;
    value.m_Kind = BpxSTEPValueKind::List;
    value.m_Values = values;
    return value;
}

BpxSTEPValue BpxSTEPValue::MakeTyped(const std::string& type,
                                    const std::vector<BpxSTEPValue>& values)
{
    BpxSTEPValue value;
    value.m_Kind = BpxSTEPValueKind::Typed;
    value.m_Type = type;
    value.m_Values = values;
    return value;
}

double BpxSTEPValue::AsReal(double fallback) const
{
    switch (m_Kind)
    {
    case BpxSTEPValueKind::Integer:
    case BpxSTEPValueKind::Real:
        return m_Real;
    case BpxSTEPValueKind::String:
        return std::atof(m_Text.c_str());
    case BpxSTEPValueKind::Typed:
        if (!m_Values.empty())
        {
            return m_Values.front().AsReal(fallback);
        }
        return fallback;
    default:
        return fallback;
    }
}

long long BpxSTEPValue::AsInteger(long long fallback) const
{
    if (m_Kind == BpxSTEPValueKind::Integer)
    {
        return m_Integer;
    }
    if (m_Kind == BpxSTEPValueKind::Real)
    {
        return static_cast<long long>(m_Real);
    }
    if (m_Kind == BpxSTEPValueKind::Typed && !m_Values.empty())
    {
        return m_Values.front().AsInteger(fallback);
    }
    return fallback;
}

bool BpxSTEPValue::AsBool(bool fallback) const
{
    if (m_Kind == BpxSTEPValueKind::Enumeration)
    {
        return m_Text == "T" || m_Text == "TRUE" || m_Text == "True";
    }
    if (m_Kind == BpxSTEPValueKind::Integer)
    {
        return m_Integer != 0;
    }
    return fallback;
}

std::string BpxSTEPValue::AsString(const std::string& fallback) const
{
    if (m_Kind == BpxSTEPValueKind::String || m_Kind == BpxSTEPValueKind::Enumeration ||
        m_Kind == BpxSTEPValueKind::Binary || m_Kind == BpxSTEPValueKind::Typed)
    {
        if (m_Kind == BpxSTEPValueKind::Typed && !m_Values.empty())
        {
            return m_Values.front().AsString(fallback);
        }
        return m_Text;
    }
    return fallback;
}

BpxId BpxSTEPValue::AsReference(BpxId fallback) const
{
    if (m_Kind == BpxSTEPValueKind::Reference)
    {
        return m_Reference;
    }
    if (m_Kind == BpxSTEPValueKind::Typed && !m_Values.empty())
    {
        return m_Values.front().AsReference(fallback);
    }
    return fallback;
}
}  // namespace BpxNsIo

