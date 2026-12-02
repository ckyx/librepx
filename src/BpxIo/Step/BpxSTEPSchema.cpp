#include "BpxSTEPSchema.h"

#include "BpxSTEPUtil.h"
#include "BpxNs.h"

namespace BpxNsIo
{

std::string BpxSTEPSchema::Normalize(const std::string& schema)
{
    std::string upper = BpxNsIo::ToUpper(BpxNsIo::Trim(schema));
    if (upper == "AP203" || upper == "CONFIG_CONTROL_DESIGN" ||
        upper.find("CONFIG_CONTROL_DESIGN") != std::string::npos)
    {
        return "AP203";
    }
    if (upper == "AP214" || upper == "AUTOMOTIVE_DESIGN" ||
        upper.find("AUTOMOTIVE_DESIGN") != std::string::npos)
    {
        return "AP214";
    }
    return "AP214";
}

bool BpxSTEPSchema::IsSupportedSchema(const std::string& schema)
{
    const std::string normalized = Normalize(schema);
    return normalized == "AP203" || normalized == "AP214";
}

std::string BpxSTEPSchema::FileSchemaHeader(const std::string& schema)
{
    if (Normalize(schema) == "AP203")
    {
        return "CONFIG_CONTROL_DESIGN { 1 0 10303 203 1 1 1 1 }";
    }
    return "AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }";
}

std::string BpxSTEPSchema::DefaultSchema()
{
    return "AP214";
}
}  // namespace BpxNsIo

