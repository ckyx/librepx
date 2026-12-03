/**
 * @file    BpxShapeRebuildAlgo.cpp
 * @brief   形状重建实现：几何克隆 + 顶点/边池化 + 递归装配
 * @ingroup Algorithms
 */

#include "BpxShapeRebuildAlgo.h"

#include "BpxCurve2d.h"
#include "BpxCurve3d.h"
#include "BpxSurface3d.h"
#include "BpxTpCoEdge.h"
#include "BpxTpCompound.h"
#include "BpxTpEdge.h"
#include "BpxTpFace.h"
#include "BpxTpGraph.h"
#include "BpxTpShell.h"
#include "BpxTpSolid.h"
#include "BpxTpVertex.h"
#include "BpxTpWire.h"

#include <cmath>
#include <stdexcept>
#include <vector>
#include "BpxNs.h"

namespace BpxNsAlgorithms
{

namespace
{

struct RebuildContext
{
    BpxTpStorage& Storage;
    double Tolerance = 0.0;

    std::vector<BpxPoint3d> Points;
    std::vector<BpxTpVertex*> Vertices;
    std::vector<BpxTpEdge*> Edges;

    BpxTpVertex& VertexAt(const BpxPoint3d& point)
    {
        for (std::size_t i = 0; i < Points.size(); ++i)
        {
            if (Points[i].Distance2(point) <= Tolerance * Tolerance)
            {
                return *Vertices[i];
            }
        }

        Points.push_back(point);
        Vertices.push_back(&Storage.CreateVertex(point));
        return *Vertices.back();
    }

    static BpxOrientation Flipped(BpxOrientation orientation)
    {
        return orientation == BpxOrientation::Forward
            ? BpxOrientation::Reversed
            : BpxOrientation::Forward;
    }

    /// 同一条边（几何 + 参数区间一致）只建一次，保证缝上共用同一条边
    /// @param reversed 命中反向使用的已有边时置 true（调用方需翻转 coedge 方向）
    BpxTpEdge* MatchEdge(const BpxTpEdge& source, bool& reversed) const
    {
        const double sourceMid = (source.FirstParameter() + source.LastParameter()) * 0.5;

        const BpxPoint3d sourceStart = source.Curve().Value(source.FirstParameter());
        const BpxPoint3d sourceEnd = source.Curve().Value(source.LastParameter());
        const BpxPoint3d sourceMiddle = source.Curve().Value(sourceMid);

        for (BpxTpEdge* existing : Edges)
        {
            if (std::fabs(source.FirstParameter() - existing->FirstParameter()) > Tolerance
                || std::fabs(source.LastParameter() - existing->LastParameter()) > Tolerance)
            {
                continue;
            }

            const double existingMid =
                (existing->FirstParameter() + existing->LastParameter()) * 0.5;

            const BpxPoint3d existingStart =
                existing->Curve().Value(existing->FirstParameter());
            const BpxPoint3d existingEnd =
                existing->Curve().Value(existing->LastParameter());
            const BpxPoint3d existingMiddle = existing->Curve().Value(existingMid);

            if (sourceMiddle.Distance2(existingMiddle) > Tolerance * Tolerance)
            {
                continue;
            }

            if (sourceStart.Distance2(existingStart) <= Tolerance * Tolerance
                && sourceEnd.Distance2(existingEnd) <= Tolerance * Tolerance)
            {
                reversed = false;
                return existing;
            }

            if (sourceStart.Distance2(existingEnd) <= Tolerance * Tolerance
                && sourceEnd.Distance2(existingStart) <= Tolerance * Tolerance)
            {
                reversed = true;
                return existing;
            }
        }

        reversed = false;
        return nullptr;
    }

    BpxTpEdge& EdgeFor(const BpxTpEdge& source, bool& reversed)
    {
        if (BpxTpEdge* existing = MatchEdge(source, reversed))
        {
            return *existing;
        }

        BpxTpVertex& start = VertexAt(source.Curve().Value(source.FirstParameter()));
        BpxTpVertex& end = VertexAt(source.Curve().Value(source.LastParameter()));

        BpxTpEdge& edge = Storage.CreateEdge(
            source.Curve().Clone(), start, end,
            source.FirstParameter(), source.LastParameter(),
            source.Orientation(), Tolerance);

        Edges.push_back(&edge);
        reversed = false;
        return edge;
    }

    BpxTpWire& WireOf(const BpxTpWire& source)
    {
        BpxTpWire& wire = Storage.CreateWire(source.Orientation());

        for (std::size_t i = 0; i < source.CoEdgeCount(); ++i)
        {
            const BpxTpCoEdge& coEdge = source.GetCoEdge(i);

            bool reversed = false;
            BpxTpEdge& edge = EdgeFor(coEdge.GetEdge(), reversed);
            const BpxOrientation orientation = reversed
                ? Flipped(coEdge.Orientation())
                : coEdge.Orientation();

            if (coEdge.HasPCurve())
            {
                Storage.AddCoEdge(wire, Storage.CreateCoEdge(
                    edge, orientation, coEdge.PCurve()->Clone()));
            }
            else
            {
                Storage.AddCoEdge(wire, Storage.CreateCoEdge(edge, orientation));
            }
        }

        return wire;
    }

    BpxTpFace& FaceOf(const BpxTpFace& source)
    {
        BpxTpWire& outerWire = WireOf(source.OuterWire());

        BpxTpFace& face = Storage.CreateFace(
            source.Surface().Clone(), outerWire, source.Orientation());

        for (std::size_t i = 0; i < source.InnerWireCount(); ++i)
        {
            BpxTpWire& innerWire = WireOf(source.GetInnerWire(i));
            Storage.AddInnerWire(face, innerWire);
        }

        return face;
    }

    BpxTpShell& ShellOf(const BpxTpShell& source)
    {
        BpxTpShell& shell = Storage.CreateShell();

        for (std::size_t i = 0; i < source.FaceCount(); ++i)
        {
            Storage.AddFace(shell, FaceOf(source.GetFace(i)));
        }

        return shell;
    }

    BpxTpSolid& SolidOf(const BpxTpSolid& source)
    {
        BpxTpSolid& solid = Storage.CreateSolid(ShellOf(source.OuterShell()));

        for (std::size_t i = 0; i < source.InnerShellCount(); ++i)
        {
            Storage.AddInnerShell(solid, ShellOf(source.GetInnerShell(i)));
        }

        return solid;
    }

    BpxTpShape* ShapeOf(const BpxTpShape& source)
    {
        switch (source.ShapeType())
        {
        case BpxShapeType::Vertex:
            return &VertexAt(static_cast<const BpxTpVertex&>(source).Point());
        case BpxShapeType::Edge:
        {
            bool reversed = false;
            return &EdgeFor(static_cast<const BpxTpEdge&>(source), reversed);
        }
        case BpxShapeType::Wire:
            return &WireOf(static_cast<const BpxTpWire&>(source));
        case BpxShapeType::Face:
            return &FaceOf(static_cast<const BpxTpFace&>(source));
        case BpxShapeType::Shell:
            return &ShellOf(static_cast<const BpxTpShell&>(source));
        case BpxShapeType::Solid:
            return &SolidOf(static_cast<const BpxTpSolid&>(source));
        case BpxShapeType::Compound:
        {
            const BpxTpCompound& compound = static_cast<const BpxTpCompound&>(source);
            BpxTpCompound& copy = Storage.CreateCompound();

            for (std::size_t i = 0; i < compound.ShapeCount(); ++i)
            {
                BpxTpShape* child = ShapeOf(compound.GetShape(i));
                if (child == nullptr)
                {
                    throw std::invalid_argument("BpxShapeRebuildAlgo: unsupported child shape");
                }
                Storage.AddShape(copy, *child);
            }

            return &copy;
        }
        default:
            return nullptr;
        }
    }
};

}  // namespace

BpxTpShape& BpxShapeRebuildAlgo::RebuildInto(
    BpxTpStorage& storage,
    const BpxTpShape& source,
    double linearTolerance)
{
    RebuildContext context{ storage };
    context.Tolerance = linearTolerance > 0.0
        ? linearTolerance
        : storage.Tolerance().linear;

    BpxTpShape* rebuilt = context.ShapeOf(source);

    if (rebuilt == nullptr || rebuilt->IsNull())
    {
        throw std::invalid_argument("BpxShapeRebuildAlgo: unsupported shape type");
    }

    return *rebuilt;
}

BpxResult<BpxShape> BpxShapeRebuildAlgo::Rebuild(
    const BpxTpShape& source,
    double linearTolerance)
{
    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();

    BpxTpShape* rebuilt = nullptr;

    try
    {
        rebuilt = &RebuildInto(graph->Storage(), source, linearTolerance);
    }
    catch (const std::invalid_argument&)
    {
        return BpxFail<BpxShape>(BpxStatus::Unsupported);
    }

    return BpxOk(BpxShape(std::move(graph), rebuilt));
}

}  // namespace BpxNsAlgorithms
