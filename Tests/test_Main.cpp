#include <array>

#include "BpxNs.h"
#include "TestShapes.h"

// 全库类型都在 BpxNs<模块名> 命名空间里，用例里直接用短名
using namespace BpxNsFoundation;
using namespace BpxNsMath;
using namespace BpxNsGeometry;
using namespace BpxNsShape;
using namespace BpxNsTopology;
using namespace BpxNsMesh;
using namespace BpxNsModeling;
using namespace BpxNsAlgorithms;
using namespace BpxNsIo;
using namespace BpxNsVisual;
using namespace TestShapes;
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <vector>

#include "BpxLine3d.h"
#include "BpxPlaneSurface.h"
#include "BpxPoint3d.h"
#include "BpxShape.h"
#include "BpxVector3d.h"
#include "BpxViewer.h"
#include "BpxVShape.h"

namespace
{
bool WindowTestsEnabled()
{
    const char* value = std::getenv("LIBREPX_RUN_WINDOW_TESTS");
    return value != nullptr && std::strcmp(value, "1") == 0;
}

BpxVector3d LocalDelta(const BpxPoint3d& from, const BpxPoint3d& to)
{
    return BpxVector3d(
        to.X() - from.X(),
        to.Y() - from.Y(),
        to.Z() - from.Z());
}
}  // namespace

int main()
{
    const double dx = 100.0;
    const double dy = 80.0;
    const double dz = 60.0;

    const std::array<BpxPoint3d, 8> p = {
        BpxPoint3d(0.0, 0.0, 0.0),   // 0
        BpxPoint3d(dx, 0.0, 0.0),    // 1
        BpxPoint3d(dx, dy, 0.0),     // 2
        BpxPoint3d(0.0, dy, 0.0),    // 3
        BpxPoint3d(0.0, 0.0, dz),    // 4
        BpxPoint3d(dx, 0.0, dz),     // 5
        BpxPoint3d(dx, dy, dz),      // 6
        BpxPoint3d(0.0, dy, dz),     // 7
    };

    // 1) Vertex
    std::array<BpxShape, 8> vertex;
    for (int i = 0; i < 8; ++i)
    {
        vertex[i] = MakeVertex(p[i]);
    }

    // 2) Edge：12 条棱，顶点来自独立 Maker，跨图组合
    const auto makeEdge = [&](int a, int b)
    {
        const BpxLine3d line(p[a], LocalDelta(p[a], p[b]));
        return MakeEdge(vertex[a], vertex[b], line, 0.0, 1.0);
    };
    const BpxShape e01 = makeEdge(0, 1);
    const BpxShape e12 = makeEdge(1, 2);
    const BpxShape e23 = makeEdge(2, 3);
    const BpxShape e30 = makeEdge(3, 0);
    const BpxShape e45 = makeEdge(4, 5);
    const BpxShape e56 = makeEdge(5, 6);
    const BpxShape e67 = makeEdge(6, 7);
    const BpxShape e74 = makeEdge(7, 4);
    const BpxShape e04 = makeEdge(0, 4);
    const BpxShape e15 = makeEdge(1, 5);
    const BpxShape e26 = makeEdge(2, 6);
    const BpxShape e37 = makeEdge(3, 7);

    // 3) Wire：每个面一条闭合线框，复用同一条边的句柄
    const auto makeWire = [&](std::vector<BpxShape> edges)
    {
        return MakeWire(std::move(edges), true);
    };
    const BpxShape wBottom = makeWire({e01, e12, e23, e30});
    const BpxShape wTop = makeWire({e45, e56, e67, e74});
    const BpxShape wFront = makeWire({e01, e15, e45, e04});
    const BpxShape wBack = makeWire({e37, e67, e26, e23});
    const BpxShape wLeft = makeWire({e04, e74, e37, e30});
    const BpxShape wRight = makeWire({e12, e26, e56, e15});

    // 4) Face：每个面配一张平面，法向朝外
    const auto makeSurface = [](const BpxPoint3d& origin,
                                const BpxVector3d& u,
                                const BpxVector3d& v)
    {
        return BpxMakeHandle<BpxPlaneSurface>(origin, u, v);
    };
    const BpxShape fBottom = MakeFace(
        makeSurface(p[0], LocalDelta(p[0], p[3]), LocalDelta(p[0], p[1])), wBottom);
    const BpxShape fTop = MakeFace(
        makeSurface(p[4], LocalDelta(p[4], p[5]), LocalDelta(p[4], p[7])), wTop);
    const BpxShape fFront = MakeFace(
        makeSurface(p[0], LocalDelta(p[0], p[1]), LocalDelta(p[0], p[4])), wFront);
    const BpxShape fBack = MakeFace(
        makeSurface(p[3], LocalDelta(p[3], p[7]), LocalDelta(p[3], p[2])), wBack);
    const BpxShape fLeft = MakeFace(
        makeSurface(p[0], LocalDelta(p[0], p[4]), LocalDelta(p[0], p[3])), wLeft);
    const BpxShape fRight = MakeFace(
        makeSurface(p[1], LocalDelta(p[1], p[2]), LocalDelta(p[1], p[5])), wRight);

    // 5) Shell
    const BpxShape shell = MakeShell(
        {fBottom, fTop, fFront, fBack, fLeft, fRight});

    // 6) Solid
    const BpxShape solid = MakeSolid(shell);

    if (solid.IsNull())
    {
        std::printf("Bottom-up build failed: empty solid\n");
        return 1;
    }

    BpxVShape visual(solid, 16, 0.1);
    std::printf(
        "Bottom-up cube %.0f x %.0f x %.0f: vertices=%zu, edges=12, wires=6, faces=6, "
        "triangles=%zu, lines=%zu, points=%zu\n",
        dx, dy, dz, vertex.size(),
        visual.Mesh().TriangleCount(),
        visual.LineVertexCount(),
        visual.PointVertexCount());

    if (!WindowTestsEnabled())
    {
        std::printf("Set LIBREPX_RUN_WINDOW_TESTS=1 to open the 3D viewer.\n");
        return 0;
    }

    try
    {
        BpxViewer viewer;
        viewer.Display(visual);
    }
    catch (const std::exception& error)
    {
        std::printf("GL failed: %s\n", error.what());
        return 1;
    }

    return 0;
}
