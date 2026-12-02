#include "BpxSTEPInstance.h"
#include "BpxNs.h"

namespace BpxNsIo
{

BpxSTEPInstance::BpxSTEPInstance(const BpxSTEPContext& context, BpxId id)
    : m_Context(&context)
    , m_Entity(context.FindEntity(id))
    , m_Id(id)
{
}

bool BpxSTEPInstance::IsValid() const noexcept
{
    return m_Entity != nullptr;
}

BpxId BpxSTEPInstance::Id() const noexcept
{
    return m_Id;
}

const BpxSTEPEntity* BpxSTEPInstance::Entity() const noexcept
{
    return m_Entity;
}

const std::string& BpxSTEPInstance::TypeName() const noexcept
{
    static const std::string empty;
    return m_Entity != nullptr ? m_Entity->TypeName() : empty;
}

const BpxSTEPValue* BpxSTEPInstance::Arg(std::size_t index) const noexcept
{
    return m_Entity != nullptr ? m_Entity->Arg(index) : nullptr;
}

const BpxSTEPValue* BpxSTEPInstance::Component(const std::string& type) const noexcept
{
    return m_Entity != nullptr ? m_Entity->Component(type) : nullptr;
}
}  // namespace BpxNsIo

