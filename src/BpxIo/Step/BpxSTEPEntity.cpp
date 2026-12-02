#include "BpxSTEPEntity.h"
#include "BpxNs.h"

namespace BpxNsIo
{

BpxSTEPEntity::BpxSTEPEntity(BpxId id,
                             const std::string& type,
                             const std::vector<BpxSTEPValue>& args)
    : m_Id(id)
    , m_TypeName(type)
    , m_Args(args)
{
}

BpxSTEPEntity BpxSTEPEntity::MakeComplex(BpxId id,
                                         const std::vector<BpxSTEPValue>& components)
{
    BpxSTEPEntity entity;
    entity.m_Id = id;
    entity.m_Complex = true;
    entity.m_Components = components;
    return entity;
}

BpxId BpxSTEPEntity::Id() const noexcept
{
    return m_Id;
}

bool BpxSTEPEntity::IsComplex() const noexcept
{
    return m_Complex;
}

const std::string& BpxSTEPEntity::TypeName() const noexcept
{
    return m_TypeName;
}

const std::vector<BpxSTEPValue>& BpxSTEPEntity::Args() const noexcept
{
    return m_Args;
}

const std::vector<BpxSTEPValue>& BpxSTEPEntity::Components() const noexcept
{
    return m_Components;
}

bool BpxSTEPEntity::HasType(const std::string& type) const noexcept
{
    if (!m_Complex)
    {
        return m_TypeName == type;
    }
    for (const BpxSTEPValue& component : m_Components)
    {
        if (component.IsTyped() && component.TypeName() == type)
        {
            return true;
        }
    }
    return false;
}

const BpxSTEPValue* BpxSTEPEntity::Component(const std::string& type) const noexcept
{
    for (const BpxSTEPValue& component : m_Components)
    {
        if (component.IsTyped() && component.TypeName() == type)
        {
            return &component;
        }
    }
    return nullptr;
}

const BpxSTEPValue* BpxSTEPEntity::Arg(std::size_t index) const noexcept
{
    return index < m_Args.size() ? &m_Args[index] : nullptr;
}
}  // namespace BpxNsIo

