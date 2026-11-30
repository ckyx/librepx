/**
 * @file BpxMeshDiagnostics.h
 * @brief 网格化参数校验
 */
#ifndef BPX_MESH_DIAGNOSTICS_H_INCLUDED
#define BPX_MESH_DIAGNOSTICS_H_INCLUDED

namespace bpx::mesh::detail
{
void ValidateDeflection(double value, const char* name);
}  // namespace bpx::mesh::detail

#endif  // BPX_MESH_DIAGNOSTICS_H_INCLUDED
