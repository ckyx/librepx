/**
 * @file    BpxSTEPSchema.h
 * @brief   STEP 应用协议与实体白名单
 * @ingroup BpxIo
 */
#ifndef BPX_IO_STEP_SCHEMA_H_INCLUDED
#define BPX_IO_STEP_SCHEMA_H_INCLUDED

#include <string>
#include "BpxNs.h"

namespace BpxNsIo
{

class BpxSTEPSchema
{
public:
    static std::string Normalize(const std::string& schema);
    static bool IsSupportedSchema(const std::string& schema);
    static std::string FileSchemaHeader(const std::string& schema);
    static std::string DefaultSchema();
};

}  // namespace BpxNsIo
#endif // BPX_IO_STEP_SCHEMA_H_INCLUDED
