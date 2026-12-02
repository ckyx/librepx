/**
 * @file    BpxShaderProgram.h
 * @brief   GLSL 着色器程序封装，含编译链接错误诊断与 uniform 缓存
 * @ingroup GLViewer
 *
 * @details
 *   构造即编译并链接，失败时抛出带日志原文的 std::runtime_error，
 *   省去调用方自己去查 GL 错误码的麻烦。
 *
 *   uniform 位置按名称缓存：每帧设置同一批 uniform 时不再重复查询驱动，
 *   对绘制循环里的调用次数比较友好。
 *
 * @par 所有权
 *   独占一个 program 对象，析构时删除。禁止拷贝，避免两个对象析构同一次句柄。
 */
#ifndef BPX_GLVIEWER_SHADERPROGRAM_H_INCLUDED
#define BPX_GLVIEWER_SHADERPROGRAM_H_INCLUDED

#include "BpxGlFunctions.h"
#include "BpxMat4.h"

#include <string>
#include <unordered_map>
#include "BpxNs.h"

namespace BpxNsVisual
{

class BpxShaderProgram final
{
public:
    /**
     * @brief 编译并链接着色器程序
     * @param gl             已加载的入口点函数表，生命周期必须长于本对象
     * @param vertexSource   顶点着色器源码，使用 GLSL 330 core
     * @param fragmentSource 片元着色器源码
     * @throw std::runtime_error 编译或链接失败，消息内含驱动返回的日志
     */
    BpxShaderProgram(const BpxNsVisual::GlFunctions& gl,
                     const std::string& vertexSource,
                     const std::string& fragmentSource);

    ~BpxShaderProgram();

    BpxShaderProgram(const BpxShaderProgram&) = delete;
    BpxShaderProgram& operator=(const BpxShaderProgram&) = delete;
    BpxShaderProgram(BpxShaderProgram&&) = delete;
    BpxShaderProgram& operator=(BpxShaderProgram&&) = delete;

    /// 设为当前程序
    void Use() const;

    /// 底层 program 句柄，仅在需要直接调用 GL 时使用
    BpxNsVisual::GlUint Id() const noexcept;

    /// 查询 uniform 位置，结果按名称缓存，找不到返回 -1
    BpxNsVisual::GlInt UniformLocation(const std::string& name) const;

    /// 设置 4x4 矩阵 uniform
    void SetMatrix4(const std::string& name, const BpxMat4& value) const;

    /// 设置三维向量 uniform
    void SetVec3(const std::string& name, float x, float y, float z) const;

    /// 设置标量 uniform
    void SetFloat(const std::string& name, float value) const;

private:
    const BpxNsVisual::GlFunctions* m_Gl;
    BpxNsVisual::GlUint m_Program;
    mutable std::unordered_map<std::string, BpxNsVisual::GlInt> m_Uniforms;
};

}  // namespace BpxNsVisual
#endif // BPX_GLVIEWER_SHADERPROGRAM_H_INCLUDED
