//==============================================================================
// test_BpxViewer.cpp
//
// 覆盖 BpxViewer：选项默认值、隐藏窗口上下文、单帧渲染。
// 凡是需要真实 GL 上下文的用例都要求环境变量 LIBREPX_RUN_WINDOW_TESTS=1，
// 否则直接跳过，保证 ctest 在无显示或无人看着桌面的机器上不会卡住。
//
// 手动跑一次完整窗口：
//   set LIBREPX_RUN_WINDOW_TESTS=1
//   bin\test_BpxViewer.exe --gtest_filter=ViewerWindow.*
//==============================================================================
#include <gtest/gtest.h>

#include "BpxNs.h"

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

#include "BpxLine3d.h"
#include "BpxPlaneSurface.h"
#include "BpxPoint3d.h"
#include "BpxTpStorage.h"
#include "BpxVector3d.h"

#include <cstdlib>

#ifdef LIBREPX_TEST_HAS_VISUAL
#include "BpxViewer.h"

#include <memory>
#include <string>

namespace
{
// 示例中的矩形面：120 × 80，落在 z = 0 平面上，环路在 (U, V) 上逆时针，法向 +Z
// 拓扑对象归 storage 所有，函数只返回引用，调用方需保证 storage 活得更久
BpxTpFace& BuildRectangleFace(BpxTpStorage& storage)
{
    BpxTpVertex& v0 = storage.CreateVertex(BpxPoint3d(0.0, 0.0, 0.0));
    BpxTpVertex& v1 = storage.CreateVertex(BpxPoint3d(120.0, 0.0, 0.0));
    BpxTpVertex& v2 = storage.CreateVertex(BpxPoint3d(120.0, 80.0, 0.0));
    BpxTpVertex& v3 = storage.CreateVertex(BpxPoint3d(0.0, 80.0, 0.0));

    BpxTpEdge& e0 = storage.CreateEdge(
        BpxMakeHandle<BpxLine3d>(BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(120.0, 0.0, 0.0)),
        v0, v1, 0.0, 1.0, BpxEdgeOrientation::Forward, 1e-6);
    BpxTpEdge& e1 = storage.CreateEdge(
        BpxMakeHandle<BpxLine3d>(BpxPoint3d(120.0, 0.0, 0.0), BpxVector3d(0.0, 80.0, 0.0)),
        v1, v2, 0.0, 1.0, BpxEdgeOrientation::Forward, 1e-6);
    BpxTpEdge& e2 = storage.CreateEdge(
        BpxMakeHandle<BpxLine3d>(BpxPoint3d(120.0, 80.0, 0.0), BpxVector3d(-120.0, 0.0, 0.0)),
        v2, v3, 0.0, 1.0, BpxEdgeOrientation::Forward, 1e-6);
    BpxTpEdge& e3 = storage.CreateEdge(
        BpxMakeHandle<BpxLine3d>(BpxPoint3d(0.0, 80.0, 0.0), BpxVector3d(0.0, -80.0, 0.0)),
        v3, v0, 0.0, 1.0, BpxEdgeOrientation::Forward, 1e-6);

    BpxTpWire& wire = storage.CreateWire();

    for (BpxTpEdge* edge : {&e0, &e1, &e2, &e3})
    {
        BpxTpCoEdge& coEdge = storage.CreateCoEdge(*edge, CoEdgeOrientation::Forward);
        wire.AddCoEdge(coEdge);
    }

    return storage.CreateFace(
        BpxMakeHandle<BpxPlaneSurface>(BpxPoint3d(0.0, 0.0, 0.0),
                                          BpxVector3d(1.0, 0.0, 0.0),
                                          BpxVector3d(0.0, 1.0, 0.0)),
        wire,
        FaceOrientation::Forward);
}

// 真实的 GL 上下文需要窗口系统，默认跳过
bool WindowTestsEnabled()
{
    const char* flag = std::getenv("LIBREPX_RUN_WINDOW_TESTS");
    return flag != nullptr && std::string(flag) != "0";
}
}

// VW-01 选项默认值符合文档承诺
TEST(ViewerWindow, OptionsDefaults_MatchDocumentedValues)
{
    const BpxViewerOptions options;

    EXPECT_EQ(options.Context.Width, 1280);
    EXPECT_EQ(options.Context.Height, 800);
    EXPECT_TRUE(options.Context.Visible);

    // 视场与取景系数都是正数，否则投影矩阵与相机距离会退化
    EXPECT_GT(options.FieldOfView, 0.0f);
    EXPECT_GT(options.FitMargin, 1.0f);

    // 形状外观由 BpxVProperty 决定：面/边/顶点默认全开，网格线默认关
    const BpxVProperty property;
    EXPECT_TRUE(property.ShowFaces());
    EXPECT_TRUE(property.ShowLines());
    EXPECT_TRUE(property.ShowVertices());
    EXPECT_FALSE(property.ShowMeshLines());
    EXPECT_GT(property.LineWidth(), 0.0f);
    EXPECT_GT(property.VertexPointSize(), 0.0f);

    // 环境光占比落在 [0,1]，否则片元着色会过曝或全黑
    EXPECT_GE(options.AmbientStrength, 0.0f);
    EXPECT_LE(options.AmbientStrength, 1.0f);
}

// VW-02 隐藏窗口也能拿到 3.3 core 上下文，入口点表完整
TEST(ViewerWindow, HiddenContext_LoadsCoreFunctions)
{
    if (!WindowTestsEnabled())
    {
        GTEST_SKIP() << "未设置 LIBREPX_RUN_WINDOW_TESTS=1，跳过真实 GL 上下文用例";
    }

    BpxViewerOptions options;
    options.Context.Visible = false;
    options.Context.Width = 320;
    options.Context.Height = 240;
    options.Context.SampleCount = 0;

    ASSERT_NO_THROW({
        BpxViewer viewer(options);

        EXPECT_GT(viewer.Context().FramebufferWidth(), 0);
        EXPECT_GT(viewer.Context().FramebufferHeight(), 0);
        EXPECT_FALSE(viewer.DriverInfo().empty());
    });
}

// VW-03 线框路径：只有边时也画得出来，两帧不报错
TEST(ViewerWindow, RenderWireOnce_DrawsWithoutBlocking)
{
    if (!WindowTestsEnabled())
    {
        GTEST_SKIP() << "未设置 LIBREPX_RUN_WINDOW_TESTS=1，跳过真实 GL 上下文用例";
    }

    BpxTpStorage storage;
    BpxTpFace& face = BuildRectangleFace(storage);

    // 面数据同时带外环折线与三角网格，这里只关心「能画出线」也不出错
    BpxVShape shape(&face.OuterWire(), 8);

    BpxViewerOptions options;
    options.Context.Visible = false;
    options.Context.Width = 320;
    options.Context.Height = 240;
    options.Context.SampleCount = 0;

    // 只画线框：关掉实心面，保留边线
    BpxVProperty property;
    property.SetShowFaces(false);
    property.SetShowLines(true);
    shape.SetProperty(property);

    ASSERT_NO_THROW({
        BpxViewer viewer(options);
        viewer.RenderFrame(shape);
        viewer.RenderFrame(shape);
    });
}

// VW-04 网格路径：实心面 + 边线一起绘制，两帧不报错
TEST(ViewerWindow, RenderShapeOnce_DrawsSolidFaces)
{
    if (!WindowTestsEnabled())
    {
        GTEST_SKIP() << "未设置 LIBREPX_RUN_WINDOW_TESTS=1，跳过真实 GL 上下文用例";
    }

    BpxTpStorage storage;
    BpxTpFace& face = BuildRectangleFace(storage);

    BpxVShape shape(&face, 8);

    // 一个矩形面应当被切成两个三角形
    ASSERT_TRUE(shape.Mesh().HasGeometry());
    ASSERT_EQ(shape.Mesh().TriangleCount(), 2u);

    BpxViewerOptions options;
    options.Context.Visible = false;
    options.Context.Width = 320;
    options.Context.Height = 240;
    options.Context.SampleCount = 0;

    // 实心面 + 边线 + 网格线一起画，覆盖所有绘制分支
    BpxVProperty property;
    property.SetShowFaces(true);
    property.SetShowLines(true);
    property.SetShowMeshLines(true);
    shape.SetProperty(property);

    ASSERT_NO_THROW({
        BpxViewer viewer(options);
        viewer.RenderFrame(shape);
        viewer.RenderFrame(shape);
    });
}

#else
// 未构建 bpx.visual 时保留一条占位用例，避免测试清单整体缺项
TEST(ViewerWindow, VisualModuleMissing_SkipsWithoutVisualLibrary)
{
    GTEST_SKIP() << "bpx.visual 未构建，跳过查看器用例";
}

#endif
