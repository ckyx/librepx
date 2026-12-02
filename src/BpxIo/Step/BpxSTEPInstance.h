/**
 * @file    BpxSTEPInstance.h
 * @brief   实体实例的轻量只读视图
 * @ingroup BpxIo
 */
#ifndef BPX_IO_STEP_INSTANCE_H_INCLUDED
#define BPX_IO_STEP_INSTANCE_H_INCLUDED

#include "BpxSTEPContext.h"
#include "BpxNs.h"

namespace BpxNsIo
{

class BpxSTEPInstance
{
public:
    BpxSTEPInstance() = default;
    BpxSTEPInstance(const BpxSTEPContext& context, BpxId id);

    bool IsValid() const noexcept;
    BpxId Id() const noexcept;
    const BpxSTEPEntity* Entity() const noexcept;
    const std::string& TypeName() const noexcept;
    const BpxSTEPValue* Arg(std::size_t index) const noexcept;
    const BpxSTEPValue* Component(const std::string& type) const noexcept;

private:
    const BpxSTEPContext* m_Context = nullptr;
    const BpxSTEPEntity* m_Entity = nullptr;
    BpxId m_Id = 0;
};

}  // namespace BpxNsIo
#endif // BPX_IO_STEP_INSTANCE_H_INCLUDED
