#include "BpxShellMaker.h"

#include "BpxMakerUtil.h"
#include "BpxTpFace.h"
#include "BpxTpGraph.h"
#include "BpxTpIndex.h"
#include "BpxTpShell.h"
#include "BpxTpStorage.h"

#include <stdexcept>
#include <utility>

BpxShellMaker::BpxShellMaker(
    const std::vector<std::vector<BpxPoint3d>>& faces)
{
    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();

    BpxTpShell& shell = BpxMakerUtil::MakeShell(
        graph->Storage(), faces);

    m_Shape = BpxMakeHandle<BpxShape>(std::move(graph), &shell);
}

BpxShellMaker::BpxShellMaker(
    std::vector<BpxShape> faces,
    bool closed)
{
    std::vector<BpxHandle<BpxTpFace>> faceHandles;
    faceHandles.reserve(faces.size());

    for (const BpxShape& face : faces)
    {
        faceHandles.push_back(BpxMakerUtil::RequireShape<BpxTpFace>(
            face, BpxShapeType::Face, "BpxShellMaker: face"));
    }

    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();
    BpxTpStorage& storage = graph->Storage();

    BpxTpShell& shell = storage.CreateShell();

    for (BpxHandle<BpxTpFace>& face : faceHandles)
    {
        shell.AddFace(std::move(face));
    }

    if (closed)
    {
        BpxTpIndex& index = graph->Index();
        index.Rebuild(shell);

        if (!index.IsClosedManifoldShell(shell))
        {
            throw std::invalid_argument(
                "BpxShellMaker: faces do not form a closed manifold shell");
        }
    }

    m_Shape = BpxMakeHandle<BpxShape>(std::move(graph), &shell);
}
