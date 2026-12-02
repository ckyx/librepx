/**
 * @file    BpxSTEPMapping.h
 * @brief   STEP 实体到 Bpx B-Rep 的映射
 * @ingroup BpxIo
 */
#ifndef BPX_IO_STEP_MAPPING_H_INCLUDED
#define BPX_IO_STEP_MAPPING_H_INCLUDED

#include "BpxResult.h"
#include "BpxShape.h"
#include "BpxCurve2d.h"
#include "BpxPoint2d.h"
#include "BpxSTEPContext.h"
#include "BpxSTEPLog.h"
#include "BpxSTEPOptions.h"

#include <unordered_map>
#include <vector>
#include "BpxNs.h"

namespace BpxNsIo
{

class BpxSTEPMapping
{
public:
    BpxSTEPMapping(const BpxSTEPContext& context,
                   const BpxSTEPReaderOptions& options,
                   BpxSTEPLog& log);

    BpxResult<BpxShape> Build();

private:
    struct Placement
    {
        BpxPoint3d Origin{0.0, 0.0, 0.0};
        BpxVector3d Axis{0.0, 0.0, 1.0};
        BpxVector3d RefDirection{1.0, 0.0, 0.0};
    };

    const BpxSTEPEntity& RequireEntity(BpxId id, const char* type) const;
    Placement ReadPlacement(BpxId id);
    BpxPoint3d ReadPoint(BpxId id);
    BpxVector3d ReadDirection(BpxId id);
    double ReadLength(const BpxSTEPValue& value) const;

    BpxHandle<BpxCurve3d> BuildCurve(BpxId id);
    BpxHandle<BpxSurface3d> BuildSurface(BpxId id);
    BpxTpVertex* BuildVertex(BpxId id);
    BpxTpEdge* BuildEdge(BpxId id);
    BpxTpWire* BuildWireFromLoop(BpxId loopId,
                                 BpxId surfaceId = BpxId());
    BpxTpWire* BuildWireFromPolyLoop(BpxId loopId,
                                     BpxId surfaceId = BpxId());
    BpxTpFace* BuildFace(BpxId id);
    BpxTpShell* BuildShell(BpxId id);
    BpxTpSolid* BuildSolid(BpxId id);

    BpxPoint2d ReadParameterPoint(BpxId id);
    BpxPoint2d ReadParameterDirection(BpxId id);
    BpxHandle<BpxCurve2d> BuildParameterCurve(BpxId id);
    BpxHandle<BpxCurve2d> BuildPCurve(BpxId id);
    void LoadEdgePCurves(BpxId edgeId);
    BpxHandle<BpxCurve2d> SelectPCurve(
        BpxId edgeId,
        const BpxTpEdge& edge,
        const BpxSurface3d& surface);

    bool ResolveUnitScale();
    double CurveParameter(const BpxCurve3d& curve, const BpxPoint3d& point) const;

private:
    const BpxSTEPContext& m_Context;
    BpxSTEPReaderOptions m_Options;
    BpxSTEPLog& m_Log;
    BpxHandle<BpxTpGraph> m_Graph;
    double m_UnitScale = 1.0;

    std::unordered_map<BpxId, BpxPoint3d> m_Points;
    std::unordered_map<BpxId, BpxVector3d> m_Directions;
    std::unordered_map<BpxId, BpxHandle<BpxCurve3d>> m_Curves;
    std::unordered_map<BpxId, BpxHandle<BpxCurve2d>> m_ParameterCurves;
    std::unordered_map<BpxId, std::vector<BpxHandle<BpxCurve2d>>>
        m_EdgePCurves;
    std::unordered_map<BpxId, BpxHandle<BpxSurface3d>> m_Surfaces;
    std::unordered_map<BpxId, BpxTpVertex*> m_Vertices;
    std::unordered_map<BpxId, BpxTpEdge*> m_Edges;
    std::unordered_map<BpxId, BpxTpWire*> m_Wires;
    std::unordered_map<BpxId,
        std::unordered_map<BpxId, BpxTpWire*>> m_FaceWires;
    std::unordered_map<BpxId, BpxTpFace*> m_Faces;
    std::unordered_map<BpxId, BpxTpShell*> m_Shells;
    std::unordered_map<BpxId, BpxTpSolid*> m_Solids;
};

}  // namespace BpxNsIo
#endif // BPX_IO_STEP_MAPPING_H_INCLUDED
