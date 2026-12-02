#include "BpxSTEPContext.h"
#include "BpxNs.h"

namespace BpxNsIo
{

void BpxSTEPContext::Clear()
{
    m_FileName.clear();
    m_Schema.clear();
    m_Description.clear();
    m_Entities.clear();
}

const std::string& BpxSTEPContext::FileName() const noexcept
{
    return m_FileName;
}

void BpxSTEPContext::SetFileName(const std::string& value)
{
    m_FileName = value;
}

const std::string& BpxSTEPContext::Schema() const noexcept
{
    return m_Schema;
}

void BpxSTEPContext::SetSchema(const std::string& value)
{
    m_Schema = value;
}

const std::string& BpxSTEPContext::Description() const noexcept
{
    return m_Description;
}

void BpxSTEPContext::SetDescription(const std::string& value)
{
    m_Description = value;
}

void BpxSTEPContext::AddEntity(const BpxSTEPEntity& entity)
{
    m_Entities[entity.Id()] = entity;
}

bool BpxSTEPContext::HasEntity(BpxId id) const noexcept
{
    return m_Entities.find(id) != m_Entities.end();
}

const BpxSTEPEntity* BpxSTEPContext::FindEntity(BpxId id) const noexcept
{
    const auto iterator = m_Entities.find(id);
    return iterator == m_Entities.end() ? nullptr : &iterator->second;
}

const std::unordered_map<BpxId, BpxSTEPEntity>& BpxSTEPContext::Entities() const noexcept
{
    return m_Entities;
}
}  // namespace BpxNsIo

