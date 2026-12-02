/**
 * @file    BpxGlFunctions.cpp
 * @brief   入口点加载表的实现
 */
#include "BpxGlFunctions.h"
#include "BpxNs.h"

namespace BpxNsVisual
{

namespace
{
// 统一收取一个入口点：名字与成员一一对应，缺失即记录，避免运行期空指针调用。
// 采用 decltype 推导成员类型，函数签名只写一遍，减少手抄参数出错的机会。
#define BPXGL_LOAD(field, name)                                                    \
    fn.field = reinterpret_cast<decltype(fn.field)>(getProcAddress(name));         \
    if (fn.field == nullptr && ok)                                                 \
    {                                                                              \
        error = std::string("BpxGlFunctions: missing entry point ") + (name);       \
        ok = false;                                                                \
    }
}  // namespace

bool GlFunctions::Load(void* (*getProcAddress)(const char*), std::string& error)
{
    if (getProcAddress == nullptr)
    {
        error = "BpxGlFunctions: loader callback is null";
        return false;
    }

    GlFunctions fn;
    bool ok = true;

    BPXGL_LOAD(GetString, "glGetString");
    BPXGL_LOAD(GetError, "glGetError");
    BPXGL_LOAD(ClearColor, "glClearColor");
    BPXGL_LOAD(Clear, "glClear");
    BPXGL_LOAD(Viewport, "glViewport");
    BPXGL_LOAD(Enable, "glEnable");
    BPXGL_LOAD(Disable, "glDisable");
    BPXGL_LOAD(BlendFunc, "glBlendFunc");
    BPXGL_LOAD(LineWidth, "glLineWidth");
    BPXGL_LOAD(DepthFunc, "glDepthFunc");
    BPXGL_LOAD(CullFace, "glCullFace");
    BPXGL_LOAD(PolygonOffset, "glPolygonOffset");
    BPXGL_LOAD(PolygonMode, "glPolygonMode");

    BPXGL_LOAD(GenVertexArrays, "glGenVertexArrays");
    BPXGL_LOAD(BindVertexArray, "glBindVertexArray");
    BPXGL_LOAD(DeleteVertexArrays, "glDeleteVertexArrays");

    BPXGL_LOAD(GenBuffers, "glGenBuffers");
    BPXGL_LOAD(BindBuffer, "glBindBuffer");
    BPXGL_LOAD(DeleteBuffers, "glDeleteBuffers");
    BPXGL_LOAD(BufferData, "glBufferData");

    BPXGL_LOAD(EnableVertexAttribArray, "glEnableVertexAttribArray");
    BPXGL_LOAD(VertexAttribPointer, "glVertexAttribPointer");

    BPXGL_LOAD(CreateShader, "glCreateShader");
    BPXGL_LOAD(ShaderSource, "glShaderSource");
    BPXGL_LOAD(CompileShader, "glCompileShader");
    BPXGL_LOAD(GetShaderiv, "glGetShaderiv");
    BPXGL_LOAD(GetShaderInfoLog, "glGetShaderInfoLog");
    BPXGL_LOAD(DeleteShader, "glDeleteShader");

    BPXGL_LOAD(CreateProgram, "glCreateProgram");
    BPXGL_LOAD(AttachShader, "glAttachShader");
    BPXGL_LOAD(LinkProgram, "glLinkProgram");
    BPXGL_LOAD(GetProgramiv, "glGetProgramiv");
    BPXGL_LOAD(GetProgramInfoLog, "glGetProgramInfoLog");
    BPXGL_LOAD(DeleteProgram, "glDeleteProgram");
    BPXGL_LOAD(UseProgram, "glUseProgram");

    BPXGL_LOAD(GetUniformLocation, "glGetUniformLocation");
    BPXGL_LOAD(UniformMatrix4fv, "glUniformMatrix4fv");
    BPXGL_LOAD(Uniform3f, "glUniform3f");
    BPXGL_LOAD(Uniform1f, "glUniform1f");

    BPXGL_LOAD(DrawArrays, "glDrawArrays");

    if (!ok)
    {
        // 失败时不落到半成品上：调用方继续用旧表就是空指针。
        return false;
    }

    *this = fn;
    error.clear();
    return true;
}

#undef BPXGL_LOAD
}  // namespace BpxNsVisual

