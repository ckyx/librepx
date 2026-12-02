/**
 * @file    BpxSTEPContext.h
 * @brief   STEP 文档上下文：头信息 + 实体表
 * @ingroup BpxIo
 */
#ifndef BPX_IO_STEP_CONTEXT_H_INCLUDED
#define BPX_IO_STEP_CONTEXT_H_INCLUDED

#include "BpxSTEPEntity.h"

#include <string>
#include <unordered_map>
#include <vector>
#include "BpxNs.h"

namespace BpxNsIo
{

class BpxSTEPContext
{
public:
    void Clear();

    const std::string& FileName() const noexcept;
    void SetFileName(const std::string& value);

    const std::string& Schema() const noexcept;
    void SetSchema(const std::string& value);

    const std::string& Description() const noexcept;
    void SetDescription(const std::string& value);

    void AddEntity(const BpxSTEPEntity& entity);
    bool HasEntity(BpxId id) const noexcept;
    const BpxSTEPEntity* FindEntity(BpxId id) const noexcept;
    const std::unordered_map<BpxId, BpxSTEPEntity>& Entities() const noexcept;

private:
    std::string m_FileName;
    std::string m_Schema;
    std::string m_Description;
    std::unordered_map<BpxId, BpxSTEPEntity> m_Entities;
};

}  // namespace BpxNsIo
#endif // BPX_IO_STEP_CONTEXT_H_INCLUDED
