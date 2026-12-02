/**
 * @file    BpxSTEPEntity.h
 * @brief   STEP 实例实体（简单实体或复杂实体）
 * @ingroup BpxIo
 */
#ifndef BPX_IO_STEP_ENTITY_H_INCLUDED
#define BPX_IO_STEP_ENTITY_H_INCLUDED

#include "BpxCore.h"
#include "BpxSTEPAstNode.h"

#include <string>
#include <vector>
#include "BpxNs.h"

namespace BpxNsIo
{

class BpxSTEPEntity
{
public:
    BpxSTEPEntity() = default;

    BpxSTEPEntity(BpxId id, const std::string& type, const std::vector<BpxSTEPValue>& args);

    static BpxSTEPEntity MakeComplex(BpxId id,
                                     const std::vector<BpxSTEPValue>& components);

    BpxId Id() const noexcept;
    bool IsComplex() const noexcept;
    const std::string& TypeName() const noexcept;
    const std::vector<BpxSTEPValue>& Args() const noexcept;
    const std::vector<BpxSTEPValue>& Components() const noexcept;

    bool HasType(const std::string& type) const noexcept;
    const BpxSTEPValue* Component(const std::string& type) const noexcept;
    const BpxSTEPValue* Arg(std::size_t index) const noexcept;

private:
    BpxId m_Id = 0;
    bool m_Complex = false;
    std::string m_TypeName;
    std::vector<BpxSTEPValue> m_Args;
    std::vector<BpxSTEPValue> m_Components;
};

}  // namespace BpxNsIo
#endif // BPX_IO_STEP_ENTITY_H_INCLUDED
