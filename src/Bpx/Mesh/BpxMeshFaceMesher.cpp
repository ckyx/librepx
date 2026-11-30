#include "BpxMeshFaceMesher.h"

#include "BpxFaceMeshBuilder.h"

namespace bpx::mesh
{
BpxMesh BuildFaceMesh(const BpxTpFace& face,
                      const BpxFaceMeshOptions& options,
                      BpxEdgeSampler& sampler)
{
    const BpxFaceMeshBuilder builder;
    return builder.BuildFaceMesh(face, options, sampler);
}
}  // namespace bpx::mesh
