/**
 * @file    BpxShaderProgram.cpp
 * @brief   着色器编译链接与 uniform 设置
 */
#include "BpxShaderProgram.h"

#include <stdexcept>
#include <utility>

namespace
{

/// 取出着色器或程序的日志文本，长度可能为 0，直接返回空串
std::string FetchLog(const bpxgl::GlFunctions& gl, bpxgl::GlUint handle, bool isShader)
{
    bpxgl::GlInt length = 0;

    if (isShader)
    {
        gl.GetShaderiv(handle, bpxgl::GL_INFO_LOG_LENGTH, &length);
    }
    else
    {
        gl.GetProgramiv(handle, bpxgl::GL_INFO_LOG_LENGTH, &length);
    }

    if (length <= 0)
    {
        return std::string();
    }

    std::string log(static_cast<std::size_t>(length), '\0');

    if (isShader)
    {
        gl.GetShaderInfoLog(handle, length, nullptr, log.data());
    }
    else
    {
        gl.GetProgramInfoLog(handle, length, nullptr, log.data());
    }

    // 日志末尾可能带零字节，裁剪掉避免打印时出现空洞
    const std::size_t end = log.find_last_not_of(std::string(1, '\0'));

    if (end == std::string::npos)
    {
        return std::string();
    }

    log.resize(end + 1);

    return log;
}

/// 编译单个着色器，失败即抛出带原文的异常
bpxgl::GlUint CompileShader(const bpxgl::GlFunctions& gl,
                            bpxgl::GlEnum type,
                            const std::string& source,
                            const char* stageName)
{
    const bpxgl::GlUint shader = gl.CreateShader(type);

    if (shader == 0)
    {
        throw std::runtime_error(std::string("BpxShaderProgram: glCreateShader failed for ") + stageName);
    }

    const char* text = source.c_str();
    gl.ShaderSource(shader, 1, &text, nullptr);
    gl.CompileShader(shader);

    bpxgl::GlInt status = 0;
    gl.GetShaderiv(shader, bpxgl::GL_COMPILE_STATUS, &status);

    if (status == bpxgl::GL_FALSE)
    {
        const std::string log = FetchLog(gl, shader, true);
        gl.DeleteShader(shader);
        throw std::runtime_error(std::string("BpxShaderProgram: compile failed for ") + stageName + ". " + log);
    }

    return shader;
}

}  // namespace

BpxShaderProgram::BpxShaderProgram(const bpxgl::GlFunctions& gl,
                                   const std::string& vertexSource,
                                   const std::string& fragmentSource) :
    m_Gl(&gl),
    m_Program(0)
{
    const bpxgl::GlUint vertexShader =
        CompileShader(gl, bpxgl::GL_VERTEX_SHADER, vertexSource, "vertex stage");
    const bpxgl::GlUint fragmentShader =
        CompileShader(gl, bpxgl::GL_FRAGMENT_SHADER, fragmentSource, "fragment stage");

    const bpxgl::GlUint program = gl.CreateProgram();

    if (program == 0)
    {
        gl.DeleteShader(vertexShader);
        gl.DeleteShader(fragmentShader);
        throw std::runtime_error("BpxShaderProgram: glCreateProgram failed");
    }

    gl.AttachShader(program, vertexShader);
    gl.AttachShader(program, fragmentShader);
    gl.LinkProgram(program);

    bpxgl::GlInt status = 0;
    gl.GetProgramiv(program, bpxgl::GL_LINK_STATUS, &status);

    // 链接完成后着色器对象即可删除，程序内部会保留编译产物
    gl.DeleteShader(vertexShader);
    gl.DeleteShader(fragmentShader);

    if (status == bpxgl::GL_FALSE)
    {
        const std::string log = FetchLog(gl, program, false);
        gl.DeleteProgram(program);
        throw std::runtime_error("BpxShaderProgram: link failed. " + log);
    }

    m_Program = program;
}

BpxShaderProgram::~BpxShaderProgram()
{
    if (m_Program != 0 && m_Gl != nullptr)
    {
        m_Gl->DeleteProgram(m_Program);
        m_Program = 0;
    }
}

void BpxShaderProgram::Use() const
{
    m_Gl->UseProgram(m_Program);
}

bpxgl::GlUint BpxShaderProgram::Id() const noexcept
{
    return m_Program;
}

bpxgl::GlInt BpxShaderProgram::UniformLocation(const std::string& name) const
{
    auto it = m_Uniforms.find(name);

    if (it != m_Uniforms.end())
    {
        return it->second;
    }

    const bpxgl::GlInt location = m_Gl->GetUniformLocation(m_Program, name.c_str());
    m_Uniforms.emplace(name, location);

    return location;
}

void BpxShaderProgram::SetMatrix4(const std::string& name, const BpxMat4& value) const
{
    const bpxgl::GlInt location = UniformLocation(name);

    if (location < 0)
    {
        return;
    }

    // 列主序与 BpxMat4 的存储顺序一致，因此 transpose 传 GL_FALSE
    m_Gl->UniformMatrix4fv(location, 1, bpxgl::GL_FALSE, value.M);
}

void BpxShaderProgram::SetVec3(const std::string& name, float x, float y, float z) const
{
    const bpxgl::GlInt location = UniformLocation(name);

    if (location < 0)
    {
        return;
    }

    m_Gl->Uniform3f(location, x, y, z);
}

void BpxShaderProgram::SetFloat(const std::string& name, float value) const
{
    const bpxgl::GlInt location = UniformLocation(name);

    if (location < 0)
    {
        return;
    }

    m_Gl->Uniform1f(location, value);
}
