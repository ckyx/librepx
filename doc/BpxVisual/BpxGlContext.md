# BpxGlContext 窗口与 GL 上下文封装

- 头文件 `src/BpxVisual/BpxGlContext.h`
- 所属库 `bpx_visual`（产物 `bpx.visual.lib` / `bpx.visual.dll`）
- 模块 可视化 · 窗口系统
- 测试 由 `Tests/test_BpxViewer.cpp` 的 VW-01 覆盖

## 职责

这是可视化模块里**唯一**接触窗口系统（GLFW）的位置。对外只暴露四件事：

1. 事件轮询与关闭请求
2. 缓冲交换
3. 绘制区尺寸
4. GL 入口点函数表

头文件不包含 GLFW 与 GL 的任何头文件，全部实现细节收在 `.cpp` 的 `Impl` 结构里，
因此可视化的公开接口不会把第三方宏泄漏给调用方，这也是 `bpx.visual` 不进入
安装导出集的直接原因之一。

## BpxGlContextOptions 默认值

| 字段 | 默认 | 说明 |
| --- | --- | --- |
| `Width` | 1280 | 窗口宽度，像素 |
| `Height` | 800 | 窗口高度，像素 |
| `Title` | `"librepx GLViewer"` | 窗口标题 |
| `MajorVersion` `MinorVersion` | 3 / 3 | 请求的 GL 版本，3.3 core |
| `SampleCount` | 4 | 多重采样数，0 表示关闭 |
| `Visible` | true | 是否显示窗口，置 false 可做离屏与自动化 |

## 接口

| 成员 | 说明 |
| --- | --- |
| `explicit BpxGlContext(const BpxGlContextOptions& options = {})` | 创建窗口、上下文并加载入口点，失败抛 `std::runtime_error` |
| `bool ShouldClose() const` | 用户或系统是否请求关闭 |
| `void RequestClose()` | 主动请求关闭，供单帧渲染后退出 |
| `void PollEvents()` | 处理挂起事件，含回调与尺寸变化 |
| `void SwapBuffers()` | 交换前后缓冲 |
| `int FramebufferWidth() const` `FramebufferHeight() const` | 绘制区尺寸，已考虑高分屏缩放 |
| `void MakeCurrent()` | 显式设为当前上下文，多窗口场景使用 |
| `const BpxNsVisual::GlFunctions& Functions() const` | 入口点函数表，加载成功后才可调用 |
| `std::string DriverInfo() const` | 厂商 / 渲染器 / 版本，用于日志与排障 |
| `SetMouseButtonHandler` `SetCursorHandler` `SetScrollHandler` `SetKeyHandler` | 注册输入回调 |

## 输入回调签名

| 回调类型 | 参数 |
| --- | --- |
| `BpxMouseButtonHandler` | `int button`（GLFW 按键号）、`bool pressed`、`int mods`（修饰键掩码） |
| `BpxCursorHandler` | `double x` `double y`，窗口坐标像素，原点左上角 |
| `BpxScrollHandler` | `double yOffset`，正值为前滚，通常解释为放大 |
| `BpxKeyHandler` | `int key`（GLFW 键码）、`bool pressed`、`bool repeat` |

回调以 `std::function` 保存，可捕获状态；回调执行发生在 `PollEvents()` 内部。

## 生命周期

- 构造即创建窗口与 3.3 core 上下文并加载入口点。
- 析构按顺序销毁窗口、释放 GLFW 引用计数，**最后一个上下文销毁时**关闭 GLFW。
- 禁止拷贝与移动：窗口句柄与上下文都是唯一资源。

## 线程

窗口与上下文只能在创建它的线程使用，本类不做跨线程保护。这与 GL 本身的要求一致，
不是实现上的限制。

## 用法

```cpp
#include "BpxGlContext.h"

BpxGlContextOptions options;
options.Width = 1600;
options.Height = 900;
options.Title = "librepx 拓扑预览";
options.Visible = false;   // 离屏

BpxGlContext context(options);

context.SetKeyHandler([](int key, bool pressed, bool repeat) {
    (void)key; (void)repeat;
    if (pressed) { /* 处理按键 */ }
});

while (!context.ShouldClose())
{
    context.PollEvents();

    const BpxNsVisual::GlFunctions& gl = context.Functions();
    gl.Viewport(0, 0, context.FramebufferWidth(), context.FramebufferHeight());
    gl.ClearColor(0.09f, 0.10f, 0.12f, 1.0f);
    gl.Clear(BpxNsVisual::GL_COLOR_BUFFER_BIT | BpxNsVisual::GL_DEPTH_BUFFER_BIT);

    context.SwapBuffers();
}
```

## 相关类型

- `BpxGlContextOptions`：创建参数
- `BpxGlFunctions` / `BpxNsVisual::GlFunctions`：由本类加载并暴露的函数表
- `BpxViewer`：本类的主要使用者，内部持有一个 `BpxGlContext`
