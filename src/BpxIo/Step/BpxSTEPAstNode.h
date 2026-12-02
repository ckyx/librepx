/**
 * @file    BpxSTEPAstNode.h
 * @brief   STEP 参数值模型（递归列表 / typed value / 引用）
 * @ingroup BpxIo
 */
#ifndef BPX_IO_STEP_ASTNODE_H_INCLUDED
#define BPX_IO_STEP_ASTNODE_H_INCLUDED

#include "BpxCore.h"

#include <string>
#include <vector>
#include "BpxNs.h"

namespace BpxNsIo
{

enum class BpxSTEPValueKind
{
    Null,
    Derived,
    Integer,
    Real,
    String,
    Binary,
    Enumeration,
    Reference,
    List,
    Typed
};

class BpxSTEPValue
{
public:
    BpxSTEPValue() = default;

    static BpxSTEPValue MakeNull();
    static BpxSTEPValue MakeDerived();
    static BpxSTEPValue MakeInteger(long long value);
    static BpxSTEPValue MakeReal(double value);
    static BpxSTEPValue MakeString(const std::string& value);
    static BpxSTEPValue MakeBinary(const std::string& value);
    static BpxSTEPValue MakeEnumeration(const std::string& value);
    static BpxSTEPValue MakeReference(BpxId value);
    static BpxSTEPValue MakeList(const std::vector<BpxSTEPValue>& values);
    static BpxSTEPValue MakeTyped(const std::string& type,
                                  const std::vector<BpxSTEPValue>& values);

    BpxSTEPValueKind Kind() const noexcept
    {
        return m_Kind;
    }

    bool IsNull() const noexcept
    {
        return m_Kind == BpxSTEPValueKind::Null;
    }

    bool IsTyped() const noexcept
    {
        return m_Kind == BpxSTEPValueKind::Typed;
    }

    bool IsList() const noexcept
    {
        return m_Kind == BpxSTEPValueKind::List;
    }

    bool IsReference() const noexcept
    {
        return m_Kind == BpxSTEPValueKind::Reference;
    }

    const std::string& TypeName() const noexcept
    {
        return m_Type;
    }

    const std::string& Text() const noexcept
    {
        return m_Text;
    }

    long long Integer() const noexcept
    {
        return m_Integer;
    }

    double Real() const noexcept
    {
        return m_Real;
    }

    BpxId Reference() const noexcept
    {
        return m_Reference;
    }

    const std::vector<BpxSTEPValue>& Values() const noexcept
    {
        return m_Values;
    }

    double AsReal(double fallback = 0.0) const;
    long long AsInteger(long long fallback = 0) const;
    bool AsBool(bool fallback = false) const;
    std::string AsString(const std::string& fallback = std::string()) const;
    BpxId AsReference(BpxId fallback = 0) const;

private:
    BpxSTEPValueKind m_Kind = BpxSTEPValueKind::Null;
    std::string m_Type;
    std::string m_Text;
    long long m_Integer = 0;
    double m_Real = 0.0;
    BpxId m_Reference = 0;
    std::vector<BpxSTEPValue> m_Values;
};

}  // namespace BpxNsIo
#endif // BPX_IO_STEP_ASTNODE_H_INCLUDED
