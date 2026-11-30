# BpxViewer 查看器

- 头文件 `src/BpxVisual/BpxViewer.h`
- 所属库 `bpx_visual`（产物 `bpx.visual.lib` / `bpx.visual.dll`）
- 模块 可视化 · 渲染前端
- 测试 `Tests/test_BpxViewer.cpp`（用例编号 VW-01 到 VW-04，后三条需
  `LIBREPX_RUN_WINDOW_TESTS=1` 才运行，否则 SKIP）

## 职责

查看器**只认一份可视化数据**：`BpxVisualShape`。折线、端点与三角网格都装在里面，
由它按实体类型（顶点 / 边 / CoEdge / 环 / 面 / 壳 / 体）一次性收集好，查看器负责上传
显存并绘制。这样渲染层不需要认识拓扑语义，也不再有「线框数据源 + 网格数据源」两套入口。

内部固定使用 3.3 core 管线：两个程序对象（纯色 / 面光照）、三组顶点数组
（线、点、面），没有固定管线调用，也没有立即模式。

## 典型用法

```cpp
#include "BpxVisualShape.h"
#include "BpxViewer.h"

BpxShape shape = /* 任意形状：BpxVertexMaker/BpxSolidMaker 等产出的 Shape() */;

BpxVisualShape visual(shape, 32, 0.1);   // 采样段数、弦高容差都可选

BpxViewer viewer;
viewer.Display(visual);                  // 阻塞，直到窗口关闭
```

## BpxViewerOptions 默认值

| 字段 | 默认 | 说明 |
| --- | --- | --- |
| `Context` | `BpxGlContextOptions` 默认 | 窗口与上下文参数，1280x800、3.3 core、4x MSAA |
| `Background` | `(0.09, 0.10, 0.12)` | 背景色，线性空间 |
| `EdgeColor` | `(0.95, 0.62, 0.15)` | 边的颜色，暖橙 |
| `VertexColor` | `(0.35, 0.72, 0.95)` | 顶点的颜色，浅蓝 |
| `FaceColor` | `(0.78, 0.80, 0.84)` | 面的基色，按法向明暗 |
| `LightDirection` | `(0.35, 0.78, 0.52)` | 平行光方向，世界空间，内部归一化 |
| `AmbientStrength` | 0.35 | 环境光占比，0 表示纯方向光 |
| `FieldOfView` | 45.0 | 垂直视场角，**单位是度** |
| `VertexPointSize` | 7.0 | 顶点方形点边长，像素 |
| `FitMargin` | 1.35 | 自动取景留白系数，越大视野越宽 |
| `DrawVertices` | true | 是否绘制顶点 |
| `DrawSolidFaces` | true | 有三角网格时是否绘制实心面 |
| `DrawWireframe` | true | 绘面时是否仍叠加边线 |

采样段数（`segmentsPerEdge`）与三角化容差已移到 `BpxVisualShape` 的构造参数，
查看器不再关心它们。

`FieldOfView` 以度为单位，进入 `BpxPerspective` 前会转成弧度。

## 接口

| 成员 | 说明 |
| --- | --- |
| `explicit BpxViewer(const BpxViewerOptions& options = {})` | 创建窗口并准备渲染资源，失败抛 `std::runtime_error` |
| `void Display(const BpxVisualShape& shape)` | 上传数据并进入渲染循环，**阻塞**到窗口关闭 |
| `void RenderFrame(const BpxVisualShape& shape)` | 单帧绘制，**不交换缓冲** |
| `const BpxGlContext& Context() const` | 当前上下文，用于读帧缓冲尺寸与驱动信息 |
| `std::string DriverInfo() const` | 厂商 / 渲染器 / 版本 |
| `void ResetCamera()` | 恢复自动取景 |

`shape` 的生命周期由调用方持有，但内存早已在 `BpxVisualShape` 构造时复制成 float 数组，
上传进显存后与形状无关；`Display` 期间只读这份 CPU 数据，不会回头访问拓扑对象。

## 两种使用方式

| 方式 | 适用场景 | 调用方责任 |
| --- | --- | --- |
| `Display(shape)` | 交互式查看 | 无，函数自己处理事件、重绘、缓冲交换 |
| `RenderFrame(shape)` | 离屏渲染、自动化截图、逐帧驱动 | 自己调 `PollEvents()` 与 `SwapBuffers()` |

`RenderFrame` 不交换缓冲是刻意的：自动化截图通常要读回帧缓冲，此时不能先交换。

## 绘制顺序

面路径与线框路径是分开的两套程序与缓冲，顺序固定：

1. **面**：开 `GL_DEPTH_TEST`（`LEQUAL`），并开 `GL_POLYGON_OFFSET_FILL`
   把面往观察者远侧推 `(1.0, 2.0)`；
2. **边线**：面的深度已经写进缓冲，边线正好落在面边界上；偏移是为了让边线
   稳定地压在面之上，不会 z-fighting 闪烁；
3. **顶点**：最后画，实心模式下通常关掉（`DrawVertices = false`）；
4. 关掉深度测试，回到与线框模式一致的帧末状态。

着色公式（片元着色器）：

\[
C = C_{\text{face}} \cdot \left(a + (1-a)\left|\hat{n} \cdot \hat{l}\right|\right)
\]

其中 \(a\) 是 `AmbientStrength`，\(\hat n\) 是逐顶点法向，\(\hat l\) 是
`LightDirection`。取绝对值是为了让背向光源的面也有一点结构感。

**不开启背面剔除**：剔除一旦与数据绕序不符就会露出空洞，排查成本高，当前规模下先保证正确性。

绘制面时开启多边形偏移，线框叠加不受影响；取景统一以 `BpxVisualShape` 的
`Center()/Radius()` 为准，因此线框场景与实心场景切换时相机不会跳变。

## 相机行为

- 轨道式：以包围盒中心为旋转中心
- 初始距离由 `Radius() * FitMargin` 决定，`FieldOfView` 再决定实际取景比例
- `ResetCamera()` 把相机回到初始视角，等价于重新算一次距离
- `up` 取 +Z，与库内 Z 竖向约定一致

## 生命周期与约束

- 禁止拷贝与移动，`Impl` 独占窗口、上下文、VAO/VBO 与两个着色器程序。
- 必须在创建上下文的同一线程绘制，不支持跨线程。
- 析构按 GL 资源顺序释放：先缓冲与程序，最后上下文。

## 离屏单帧

```cpp
BpxViewerOptions options;
options.Context.Visible = false;
options.Context.Width = 1920;
options.Context.Height = 1080;

BpxVisualShape shape(shapeHandle, 16);

BpxViewer viewer(options);
viewer.RenderFrame(shape);
// 此时前端缓冲里有完整画面，可自行 glReadPixels 后处理
```

## 测试覆盖

| 用例 | 内容 | 条件 |
| --- | --- | --- |
| VW-01 | 选项默认值符合文档（含 `DrawSolidFaces`、`DrawWireframe`、`AmbientStrength` 范围） | 始终运行 |
| VW-02 | 隐藏窗口也能拿到上下文，帧缓冲尺寸与驱动信息非空 | 需 `LIBREPX_RUN_WINDOW_TESTS=1` |
| VW-03 | 只含折线的 `BpxVisualShape` 连续两帧不抛异常 | 需 `LIBREPX_RUN_WINDOW_TESTS=1` |
| VW-04 | 含三角网格的 `BpxVisualShape` 面 + 线框两帧不抛异常 | 需 `LIBREPX_RUN_WINDOW_TESTS=1` |

窗口用例默认 SKIP 的原因：CI 与无显示环境没有 GL 上下文，强行运行会让整个
测试集失败。用环境变量显式开启，语义是「我知道这台机器有屏幕」。

## 相关类型

- `BpxViewerOptions`：外观与交互参数
- `BpxVisualShape`：唯一的可视化数据来源（见 `BpxVisualShape.md`）
- `BpxGlContext` / `BpxGlContextOptions`：窗口与上下文
- `BpxTriangleMesh` / `BpxMeshBuilder`：三角网格（`BpxVisualShape` 内部使用）
- `BpxShaderProgram`：内部的着色器封装
- `BpxMat4`：MVP 计算
