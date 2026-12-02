/**
 * @file    BpxGlFunctions.h
 * @brief   现代 OpenGL 入口点加载器，只声明 GLViewer 实际用到的函数
 * @ingroup GLViewer
 *
 * @details
 *   Windows 上 opengl32.dll 只导出 GL 1.1，3.3 core 的函数必须运行期解析。
 *   这里把需要的入口点收进一个函数表结构体，由 BpxGlContext 通过
 *   glfwGetProcAddress 一次性填满，之后所有渲染代码只调用函数表，
 *   不包含任何 GL 头文件，避免 GL 宏与第三方库互相污染。
 *
 *   本文件刻意不引入 GL 头文件：
 *   - 类型别名与常量都在 BpxNsVisual 命名空间内，与真实 GL 头文件不冲突；
 *   - 缺少某个入口点时给出名称明确的错误，而不是运行期静默空指针。
 *
 * @par 线程安全
 *   加载完成后函数表只读，可并发调用；加载本身不可重入。
 */
#ifndef BPX_GLVIEWER_GLFUNCTIONS_H_INCLUDED
#define BPX_GLVIEWER_GLFUNCTIONS_H_INCLUDED

#include <cstddef>
#include <string>
#include "BpxNs.h"

namespace BpxNsVisual
{

// ----------------------------------------------------------------- GL 类型
using GlBool     = unsigned char;
using GlEnum     = unsigned int;
using GlUint     = unsigned int;
using GlInt      = int;
using GlSizei    = int;
using GlFloat    = float;
using GlChar     = char;
using GlBitfield = unsigned int;
using GlSizeiptr = std::ptrdiff_t;

// --------------------------------------------------------------- GL 常量
constexpr GlEnum GL_FALSE             = 0;
constexpr GlEnum GL_TRUE              = 1;
constexpr GlEnum GL_POINTS            = 0x0000;
constexpr GlEnum GL_LINES             = 0x0001;
constexpr GlEnum GL_TRIANGLES          = 0x0004;
constexpr GlEnum GL_DEPTH_BUFFER_BIT  = 0x0100;
constexpr GlEnum GL_COLOR_BUFFER_BIT  = 0x4000;
constexpr GlEnum GL_LINE_SMOOTH       = 0x0B20;
constexpr GlEnum GL_DEPTH_TEST        = 0x0B71;
constexpr GlEnum GL_CULL_FACE         = 0x0B44;
constexpr GlEnum GL_BACK              = 0x0405;
constexpr GlEnum GL_LESS              = 0x0201;
constexpr GlEnum GL_LEQUAL            = 0x0203;
constexpr GlEnum GL_POLYGON_OFFSET_FILL = 0x8037;
constexpr GlEnum GL_BLEND             = 0x0BE2;
constexpr GlEnum GL_SRC_ALPHA         = 0x0302;
constexpr GlEnum GL_ONE_MINUS_SRC_ALPHA = 0x0303;
constexpr GlEnum GL_FLOAT             = 0x1406;
constexpr GlEnum GL_ARRAY_BUFFER      = 0x8892;
constexpr GlEnum GL_STATIC_DRAW       = 0x88E4;
constexpr GlEnum GL_VERTEX_SHADER     = 0x8B31;
constexpr GlEnum GL_FRAGMENT_SHADER   = 0x8B30;
constexpr GlEnum GL_COMPILE_STATUS    = 0x8B81;
constexpr GlEnum GL_LINK_STATUS       = 0x8B82;
constexpr GlEnum GL_INFO_LOG_LENGTH   = 0x8B84;
constexpr GlEnum GL_VENDOR            = 0x1F00;
constexpr GlEnum GL_RENDERER          = 0x1F01;
constexpr GlEnum GL_VERSION           = 0x1F02;
constexpr GlEnum GL_PROGRAM_POINT_SIZE = 0x8642;
constexpr GlEnum GL_FRONT_AND_BACK     = 0x0408;
constexpr GlEnum GL_LINE              = 0x1B01;
constexpr GlEnum GL_FILL              = 0x1B02;

/**
 * @brief 现代 GL 入口点函数表
 * @details 全部成员初始为 nullptr，Load 成功后可视为只读。
 */
struct GlFunctions
{
    const GlChar* (*GetString)(GlEnum name) = nullptr;
    GlEnum (*GetError)() = nullptr;
    void (*ClearColor)(GlFloat r, GlFloat g, GlFloat b, GlFloat a) = nullptr;
    void (*Clear)(GlBitfield mask) = nullptr;
    void (*Viewport)(GlInt x, GlInt y, GlSizei width, GlSizei height) = nullptr;
    void (*Enable)(GlEnum cap) = nullptr;
    void (*Disable)(GlEnum cap) = nullptr;
    void (*BlendFunc)(GlEnum src, GlEnum dst) = nullptr;
    void (*LineWidth)(GlFloat width) = nullptr;
    void (*DepthFunc)(GlEnum func) = nullptr;
    void (*CullFace)(GlEnum mode) = nullptr;
    void (*PolygonOffset)(GlFloat factor, GlFloat units) = nullptr;
    void (*PolygonMode)(GlEnum face, GlEnum mode) = nullptr;

    void (*GenVertexArrays)(GlSizei n, GlUint* arrays) = nullptr;
    void (*BindVertexArray)(GlUint array) = nullptr;
    void (*DeleteVertexArrays)(GlSizei n, const GlUint* arrays) = nullptr;

    void (*GenBuffers)(GlSizei n, GlUint* buffers) = nullptr;
    void (*BindBuffer)(GlEnum target, GlUint buffer) = nullptr;
    void (*DeleteBuffers)(GlSizei n, const GlUint* buffers) = nullptr;
    void (*BufferData)(GlEnum target, GlSizeiptr size, const void* data, GlEnum usage) = nullptr;

    void (*EnableVertexAttribArray)(GlUint index) = nullptr;
    void (*VertexAttribPointer)(GlUint index, GlInt size, GlEnum type, GlBool normalized,
                                GlSizei stride, const void* pointer) = nullptr;

    GlUint (*CreateShader)(GlEnum type) = nullptr;
    void (*ShaderSource)(GlUint shader, GlSizei count, const GlChar* const* source,
                         const GlInt* length) = nullptr;
    void (*CompileShader)(GlUint shader) = nullptr;
    void (*GetShaderiv)(GlUint shader, GlEnum name, GlInt* value) = nullptr;
    void (*GetShaderInfoLog)(GlUint shader, GlSizei maxLength, GlSizei* length,
                             GlChar* log) = nullptr;
    void (*DeleteShader)(GlUint shader) = nullptr;

    GlUint (*CreateProgram)() = nullptr;
    void (*AttachShader)(GlUint program, GlUint shader) = nullptr;
    void (*LinkProgram)(GlUint program) = nullptr;
    void (*GetProgramiv)(GlUint program, GlEnum name, GlInt* value) = nullptr;
    void (*GetProgramInfoLog)(GlUint program, GlSizei maxLength, GlSizei* length,
                              GlChar* log) = nullptr;
    void (*DeleteProgram)(GlUint program) = nullptr;
    void (*UseProgram)(GlUint program) = nullptr;

    GlInt (*GetUniformLocation)(GlUint program, const GlChar* name) = nullptr;
    void (*UniformMatrix4fv)(GlInt location, GlSizei count, GlBool transpose,
                             const GlFloat* value) = nullptr;
    void (*Uniform3f)(GlInt location, GlFloat x, GlFloat y, GlFloat z) = nullptr;
    void (*Uniform1f)(GlInt location, GlFloat value) = nullptr;

    void (*DrawArrays)(GlEnum mode, GlInt first, GlSizei count) = nullptr;

    /**
     * @brief 填满函数表
     * @param getProcAddress 入口点查询函数，传入 glfwGetProcAddress 即可
     * @param error          失败时写入缺失入口点的名称
     * @return 全部入口点都拿到返回 true，否则 false
     * @note  failure 时不保留半成品，函数表保持初始状态，避免误用空指针
     */
    bool Load(void* (*getProcAddress)(const char*), std::string& error);
};

}  // namespace BpxNsVisual
#endif // BPX_GLVIEWER_GLFUNCTIONS_H_INCLUDED
