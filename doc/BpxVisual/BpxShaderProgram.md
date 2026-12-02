# BpxShaderProgram GLSL 程序封装

- 头文件 `src/BpxVisual/BpxShaderProgram.h`
- 所属库 `bpx_visual`（产物 `bpx.visual.lib` / `bpx.visual.dll`）
- 模块 可视化 · GL 资源
- 测试 由 `Tests/test_BpxViewer.cpp` 间接覆盖

## 职责

把「编译 → 链接 → 删中间对象」这一套样板收进构造函数，失败时带上驱动日志，
省去调用方自己查 GL 错误码。同时按名字缓存 uniform 位置，让绘制循环里
重复设置同一批 uniform 不必每帧向驱动查询。

## 接口

| 成员 | 说明 |
| --- | --- |
| `BpxShaderProgram(const BpxNsVisual::GlFunctions& gl, const std::string& vertexSource, const std::string& fragmentSource)` | 编译并链接，失败抛 `std::runtime_error` |
| `void Use() const` | 设为当前程序 |
| `BpxNsVisual::GlUint Id() const noexcept` | 底层 program 句柄 |
| `BpxNsVisual::GlInt UniformLocation(const std::string& name) const` | 查询位置，结果缓存，找不到返回 -1 |
| `void SetMatrix4(const std::string& name, const BpxMat4& value) const` | 设置 4x4 矩阵 |
| `void SetVec3(const std::string& name, float x, float y, float z) const` | 设置三分量 |
| `void SetFloat(const std::string& name, float value) const` | 设置标量 |

## 构造期行为

1. 两次 `CreateShader`，各自 `ShaderSource` + `CompileShader`
2. 用 `GetShaderiv(GL_COMPILE_STATUS)` 检查，失败时读 `GL_INFO_LOG_LENGTH`
   与 `GetShaderInfoLog`，把原文拼进异常消息
3. `CreateProgram` + `AttachShader` + `LinkProgram`，同样检查 `GL_LINK_STATUS`
4. 链接成功后立即 `DeleteShader` 两个中间对象，失败路径也保证不泄漏

源码须为 GLSL 330 core：`#version 330 core`。

## 所有权与约束

- 独占一个 program 对象，析构时 `DeleteProgram`。
- 禁止拷贝**与移动**。禁止移动的原因是 uniform 缓存与句柄绑定在一起，
  移动本身其实安全，但保持与 `BpxGlContext`、`BpxViewer` 一致的不可搬迁约定，
  外部持有的 `this` 引用不会因容器操作失效。
- `m_Gl` 是裸指针，指向外部函数表。**函数表的生命周期必须长于本对象**，
  常见错误是在栈上临时构造 `GlFunctions` 再传进来。

## uniform 缓存

`m_Uniforms` 声明为 `mutable`，因为 `UniformLocation` 是 `const` 成员语义，
但需要写缓存。缓存键是名字字符串，值为 `GlInt`：

- 命中：直接返回，不调用驱动
- 未命中：调 `GetUniformLocation`，**包括返回 -1 的结果也缓存**
- 找不到时返回 -1，`SetXxx` 系列在位置为 -1 时静默跳过

这意味着：着色器里被优化掉的 uniform（编译器判定未使用）不会报错，只是不起作用。
调试时如果发现某个 uniform 不生效，先确认它在 GLSL 里真的被用到。

## 用法

```cpp
#include "BpxShaderProgram.h"

static const char* kVertex = R"(
#version 330 core
layout(location = 0) in vec3 aPosition;
uniform mat4 uMvp;
void main() { gl_Position = uMvp * vec4(aPosition, 1.0); }
)";

static const char* kFragment = R"(
#version 330 core
uniform vec3 uColor;
out vec4 fragColor;
void main() { fragColor = vec4(uColor, 1.0); }
)";

BpxShaderProgram program(context.Functions(), kVertex, kFragment);

program.Use();
program.SetMatrix4("uMvp", mvp);
program.SetVec3("uColor", 0.95f, 0.62f, 0.15f);
program.SetFloat("uPointSize", 7.0f);
```

## 常见问题

| 现象 | 原因 |
| --- | --- |
| 构造抛 `std::runtime_error`，消息含 GLSL 报错行号 | 源码语法或版本声明错误，按日志修正 |
| uniform 设置无效果 | 位置为 -1，着色器里该 uniform 被优化掉 |
| 析构时崩溃 | 函数表已先于本对象销毁，检查 `gl` 参数的生命周期 |

## 相关类型

- `BpxNsVisual::GlFunctions`：函数表来源
- `BpxMat4`：`SetMatrix4` 的参数类型，列主序无需转置
- `BpxViewer`：实际的唯一使用者
