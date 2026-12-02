# BpxGlFunctions 现代 GL 入口点加载器

- 头文件 `src/BpxVisual/BpxGlFunctions.h`
- 所属库 `bpx_visual`（产物 `bpx.visual.lib` / `bpx.visual.dll`）
- 模块 可视化 · GL 基础
- 测试 由 `Tests/test_BpxViewer.cpp` 间接覆盖（需要真实上下文）

## 职责

Windows 上 `opengl32.dll` 只导出 GL 1.1，3.3 core 的函数必须在运行期用
`glfwGetProcAddress` 解析。本文件把查看器实际用到的入口点收进一张函数表，
填一次之后所有渲染代码只调函数表，**不包含任何 GL 头文件**。

这样做的好处：

- GL 宏与第三方库（GLFW、系统头）互相污染的问题被彻底隔离
- 缺少入口点时能给出名称明确的错误，而不是运行期静默空指针

## 命名空间内容

### 类型别名

| 别名 | 实际类型 |
| --- | --- |
| `GlBool` | `unsigned char` |
| `GlEnum` `GlUint` `GlBitfield` | `unsigned int` |
| `GlInt` `GlSizei` | `int` |
| `GlFloat` | `float` |
| `GlChar` | `char` |
| `GlSizeiptr` | `std::ptrdiff_t` |

### 常量

约 20 个 `constexpr GlEnum`，按用途分四组：

| 组 | 常量 |
| --- | --- |
| 布尔与图元 | `GL_FALSE` `GL_TRUE` `GL_POINTS` `GL_LINES` `GL_TRIANGLES` |
| 缓冲位与状态 | `GL_DEPTH_BUFFER_BIT` `GL_COLOR_BUFFER_BIT` `GL_DEPTH_TEST` `GL_CULL_FACE` `GL_BACK` `GL_POLYGON_OFFSET_FILL` `GL_BLEND` `GL_LINE_SMOOTH` `GL_PROGRAM_POINT_SIZE` |
| 深度比较 | `GL_LESS` `GL_LEQUAL` |
| 混合 | `GL_SRC_ALPHA` `GL_ONE_MINUS_SRC_ALPHA` |
| 缓冲与着色器 | `GL_FLOAT` `GL_ARRAY_BUFFER` `GL_STATIC_DRAW` `GL_VERTEX_SHADER` `GL_FRAGMENT_SHADER` `GL_COMPILE_STATUS` `GL_LINK_STATUS` `GL_INFO_LOG_LENGTH` |
| 查询 | `GL_VENDOR` `GL_RENDERER` `GL_VERSION` |

取值与真实 GL 头文件一致，只是换了前缀，因此现场调试时可以直接对照 khronos 文档。

## GlFunctions 结构

约 30 个函数指针成员，**全部默认 nullptr**，按用途分组：

| 组 | 成员 |
| --- | --- |
| 查询 | `GetString` `GetError` |
| 帧 | `ClearColor` `Clear` `Viewport` `Enable` `Disable` `BlendFunc` `LineWidth` `DepthFunc` `CullFace` `PolygonOffset` |
| 顶点数组 | `GenVertexArrays` `BindVertexArray` `DeleteVertexArrays` |
| 缓冲 | `GenBuffers` `BindBuffer` `DeleteBuffers` `BufferData` |
| 顶点属性 | `EnableVertexAttribArray` `VertexAttribPointer` |
| 着色器 | `CreateShader` `ShaderSource` `CompileShader` `GetShaderiv` `GetShaderInfoLog` `DeleteShader` |
| 程序 | `CreateProgram` `AttachShader` `LinkProgram` `GetProgramiv` `GetProgramInfoLog` `DeleteProgram` `UseProgram` |
| uniform | `GetUniformLocation` `UniformMatrix4fv` `Uniform3f` `Uniform1f` |
| 绘制 | `DrawArrays` |

## 加载

```cpp
bool Load(void* (*getProcAddress)(const char*), std::string& error);
```

- 传入 `glfwGetProcAddress` 即可，函数指针签名刻意与 GLFW 对齐，回调可直接使用
- 返回 `true` 表示全部入口点都拿到，`false` 表示至少缺一个
- 失败时 `error` 写入缺失入口点的名称，**函数表保持初始状态**，不留半成品，
  避免后续误用部分为空的表
- 加载过程不可重入；加载完成后整张表只读，可并发调用

## 用法

```cpp
#include "BpxGlFunctions.h"
#include <GLFW/glfw3.h>

BpxNsVisual::GlFunctions gl;
std::string error;

if (!gl.Load(reinterpret_cast<void* (*)(const char*)>(glfwGetProcAddress), error))
{
    throw std::runtime_error("缺少 GL 入口点: " + error);
}

gl.ClearColor(0.09f, 0.10f, 0.12f, 1.0f);
gl.Clear(BpxNsVisual::GL_COLOR_BUFFER_BIT | BpxNsVisual::GL_DEPTH_BUFFER_BIT);
```

实际使用中不手写这段代码：`BpxGlContext` 构造时已经完成加载，通过
`Functions()` 取得表。

## 扩展方式

需要新入口点时，在 `GlFunctions` 里加一个同类型成员并默认 `nullptr`，然后在
`Load` 的加载列表里补一行。不需要新增头文件，也不需要改命名空间结构。

## 相关类型

- `BpxGlContext`：唯一调用 `Load` 的地方
- `BpxShaderProgram`：持有函数表指针并据此编译程序
