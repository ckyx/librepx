#include "BpxSolidMaker.h"

#include "BpxMakerUtil.h"
#include "BpxTpGraph.h"
#include "BpxTpShell.h"
#include "BpxTpSolid.h"
#include "BpxTpStorage.h"

#include <stdexcept>
#include <utility>

BpxSolidMaker::BpxSolidMaker(
    const std::vector<std::vector<BpxPoint3d>>& faces)
{
    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();
    BpxTpStorage& storage = graph->Storage();

    BpxTpShell& shell = BpxMakerUtil::MakeShell(storage, faces);
    BpxTpSolid& solid = storage.CreateSolid(shell);

    m_Shape = BpxMakeHandle<BpxShape>(std::move(graph), &solid);
}

BpxSolidMaker::BpxSolidMaker(
    const BpxShape& outerShell,
    std::vector<BpxShape> innerShells)
{
    BpxHandle<BpxTpShell> outer = BpxMakerUtil::RequireShape<BpxTpShell>(
        outerShell, BpxShapeType::Shell, "BpxSolidMaker: outerShell");

    std::vector<BpxHandle<BpxTpShell>> inners;
    inners.reserve(innerShells.size());

    for (const BpxShape& innerShell : innerShells)
    {
        inners.push_back(BpxMakerUtil::RequireShape<BpxTpShell>(
            innerShell, BpxShapeType::Shell, "BpxSolidMaker: innerShell"));
    }

    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();
    BpxTpStorage& storage = graph->Storage();

    BpxTpSolid& solid = storage.CreateSolid(std::move(outer));

    for (BpxHandle<BpxTpShell>& inner : inners)
    {
        solid.AddInnerShell(std::move(inner));
    }

    m_Shape = BpxMakeHandle<BpxShape>(std::move(graph), &solid);
}
