#include "BpxMeshDiagnostics.h"

#include <cmath>
#include <stdexcept>
#include <string>

namespace bpx::mesh::detail
{
void ValidateDeflection(double value, const char* name)
{
    if (!std::isfinite(value) || value <= 0.0)
    {
        throw std::invalid_argument(
            std::string("BpxIncrementalMesh: ") + name +
            " must be finite and positive");
    }
}
}  // namespace bpx::mesh::detail
