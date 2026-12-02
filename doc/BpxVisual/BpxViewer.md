# BpxViewer 查看器

- 头文件 `src/BpxVisual/BpxViewer.h`
- 所属库 `bpx_visual`（产物 `bpx.visual.lib` / `bpx.visual.dll`）
- 模块 可视化 · 渲染前端
- 测试 `Tests/test_BpxViewer.cpp`（用例编号 VW-01 到 VW-04，后三条需
  `LIBREPX_RUN_WINDOW_TESTS=1` 才运行，否则 SKIP）

## 职责

查看器**只认一份可视化数据**：`BpxVShape`。折线、端点与三角网格都装在里面，
由它按实体类型（顶点 / 边 / CoEdge / 环 / 面 / 壳 / 体）一次性收集好，查看器负责上传
显存并绘制。这样渲染层不需要认识拓扑语义，也不再有「线框数据源 + 网格数据源」两套入口。

内部固定使用 3.3 core 管线：两个程序对象（纯色 / 面光照）、三组顶点数组
（线、点、面），没有固定管线调用，也没有立即模式。

## 典型用法

```cpp
#include "BpxVShape.h"
#include "BpxViewer.h"

BpxShape shape = /* 任意形状：BpxTpStorage::CreateVertex/BpxTpStorage::CreateSolid 等产出的 Shape() */;

BpxVShape visual(shape, 32, 0.1);   // 采样段数、弦高容差都可选

BpxViewer viewer;
viewer.Display(visual);                  // 阻塞，直到窗口关闭
```

## BpxViewerOptions 默认值

| 字段 | 默认 | 说明 |
| --- | --- | --- |
| `Context` | `BpxGlContextOptions` 默认 | 窗口与上下文参数，1280x800、3.3 core、4x MSAA |
| `Background` | `(0.09, 0.10, 0.12)` | 背景色，线性空间 |
| `LightDirection` | `(0.35, 0.78, 0.52)` | 平行光方向，世界空间，内部归一化 |
| `AmbientStrength` | 0.35 | 环境光占比，0 表示纯方向光 |
| `FieldOfView` | 45.0 | 垂直视场角，**单位是度** |
| `FitMargin` | 1.35 | 自动取景留白系数，越大视野越宽 |

采样段数（`segmentsPerEdge`）与三角化容差已移到 `BpxVShape` 的构造参数，
查看器不再关心它们。

颜色、线宽与面/边/顶点/网格线的显隐不在选项里：它们属于每个形状自己的
`BpxVProperty`（`BpxVShape::Property()` / `SetProperty()`），同一窗口里多个形状
可以有不同外观。字段与默认值见 [BpxVShape.md](BpxVShape.md#显示属性)。

`FieldOfView` 以度为单位，进入 `BpxPerspective` 前会转成弧度。

## 接口

| 成员 | 说明 |
| --- | --- |
| `explicit BpxViewer(const BpxViewerOptions& options = {})` | 创建窗口并准备渲染资源，失败抛 `std::runtime_error` |
| `void Display(const BpxVShape& shape)` | 上传数据并进入渲染循环，**阻塞**到窗口关闭 |
| `void RenderFrame(const BpxVShape& shape)` | 单帧绘制，**不交换缓冲** |
| `const BpxGlContext& Context() const` | 当前上下文，用于读帧缓冲尺寸与驱动信息 |
| `std::string DriverInfo() const` | 厂商 / 渲染器 / 版本 |
| `void ResetCamera()` | 恢复自动取景 |
| `const BpxOrbitCamera& Camera() const` | 当前相机状态，可离线读取视角/距离 |
| `void SetMouseMoveHandler(BpxCursorHandler)` | 鼠标移动回调，无论是否按住左键都会触发 |

`shape` 的生命周期由调用方持有，但内存早已在 `BpxVShape` 构造时复制成 float 数组，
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
3. **网格线**（可选，`ShowMeshLines`）：用 `glPolygonMode(GL_LINE)` 复用面 VAO
   再画一遍，画完复位 `GL_FILL`；
4. **顶点**：最后画，`ShowVertices` 默认开，实体模式下可关；
5. 关掉深度测试与绑定的 VAO，回到与线框模式一致的帧末状态。

着色公式（片元着色器）：

\[
C = C_{\text{face}} \cdot \left(a + (1-a)\left|\hat{n} \cdot \hat{l}\right|\right)
\]

其中 \(a\) 是 `AmbientStrength`，\(\hat n\) 是逐顶点法向，\(\hat l\) 是
`LightDirection`。取绝对值是为了让背向光源的面也有一点结构感。

**不开启背面剔除**：剔除一旦与数据绕序不符就会露出空洞，排查成本高，当前规模下先保证正确性。

绘制面时开启多边形偏移，线框叠加不受影响；取景统一以 `BpxVShape` 的
`Center()/Radius()` 为准，因此线框场景与实心场景切换时相机不会跳变。

## 相机行为

相机状态与数学都在 `BpxOrbitCamera` 里（见 [BpxOrbitCamera.md](BpxOrbitCamera.md)），
查看器只负责把输入喂给它。

- **左键拖动旋转**：像素增量 × 0.32°，绕**当前屏幕轴**旋转（水平绕 `Up`、竖直绕 `Right`），
  因此翻到背面后拖动方向不会反；标架始终正交，不存在俯仰夹角或万向锁
- **中键拖动平移**：注视点沿屏幕平面移动，模型跟手；每像素世界长度取焦平面尺度
  `2·D·tan(fov/2)/H`，远近拖动的手感一致
- **右键拖动缩放**：向上拖放大、向下拖缩小（`exp(dy·0.01)`），锚点同样是光标位置
- **滚轮在光标处缩放**：先把光标映射到设备坐标，取该射线与焦平面的交点作为锚点，
  相机绕锚点等比缩放，因此"鼠标指着的那一点"在屏幕上不动；撞到距离夹紧边界时锚点同样不漂
- **鼠标键分工**：左键旋转、中键平移、右键缩放，三键共用同一条光标移动事件分发；
  换键或松开时重新取基准，避免跨键坐标跳变被当成位移
- **鼠标移动回调**：`SetMouseMoveHandler` 与拖拽状态无关，移动即回调，用于拾取、状态栏等；
  回调发生在内部相机更新之后，此时 `Camera()` 已是本次移动后的状态
- 初始距离由 `Radius() * FitMargin` 决定，`FieldOfView` 决定实际取景比例
- `ResetCamera()` 保留当前视角，只把距离按取景重新算一次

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

BpxVShape shape(shapeHandle, 16);

BpxViewer viewer(options);
viewer.RenderFrame(shape);
// 此时前端缓冲里有完整画面，可自行 glReadPixels 后处理
```

## 测试覆盖

| 用例 | 内容 | 条件 |
| --- | --- | --- |
| VW-01 | 选项默认值符合文档（含 `BpxVProperty` 的显隐、线宽/点边长默认值，`AmbientStrength` 范围） | 始终运行 |
| VW-02 | 隐藏窗口也能拿到上下文，帧缓冲尺寸与驱动信息非空 | 需 `LIBREPX_RUN_WINDOW_TESTS=1` |
| VW-03 | 只含折线的 `BpxVShape` 连续两帧不抛异常 | 需 `LIBREPX_RUN_WINDOW_TESTS=1` |
| VW-04 | 含三角网格的 `BpxVShape` 面 + 线框两帧不抛异常 | 需 `LIBREPX_RUN_WINDOW_TESTS=1` |

窗口用例默认 SKIP 的原因：CI 与无显示环境没有 GL 上下文，强行运行会让整个
测试集失败。用环境变量显式开启，语义是「我知道这台机器有屏幕」。

## 相关类型

- `BpxViewerOptions`：外观与交互参数
- `BpxVShape`：唯一的可视化数据来源（见 `BpxVShape.md`）
- `BpxGlContext` / `BpxGlContextOptions`：窗口与上下文
- `BpxGlMesh` / `BpxMeshToGl`：三角汤与 `BpxMesh`→三角汤转换（`BpxVShape` 内部使用）
- `BpxShaderProgram`：内部的着色器封装
- `BpxMat4`：MVP 计算
