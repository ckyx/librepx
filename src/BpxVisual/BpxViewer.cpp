/**
 * @file    BpxViewer.cpp
 * @brief   形状查看器实现，现代 GL 管线的最小组件组合
 */
#include "BpxViewer.h"

#include "BpxShaderProgram.h"

// 同上：禁止 GLFW 引入系统 GL 头文件，避免 GL_ 宏与自有常量重名
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>
#include "BpxNs.h"

namespace BpxNsVisual
{

namespace
{

/// 顶点着色器：模型空间位置直接乘 MVP，点大小由 uniform 控制
const char* const kVertexShaderSource = R"GLSL(
#version 330 core

layout(location = 0) in vec3 aPosition;

uniform mat4  uMvp;
uniform float uPointSize;

void main()
{
    gl_Position = uMvp * vec4(aPosition, 1.0);
    gl_PointSize = uPointSize;
}
)GLSL";

/// 片元着色器：纯色输出，颜色由 uniform 决定
const char* const kFragmentShaderSource = R"GLSL(
#version 330 core

uniform vec3 uColor;

out vec4 FragColor;

void main()
{
    FragColor = vec4(uColor, 1.0);
}
)GLSL";

constexpr float kPi = 3.14159265358979323846f;
constexpr float kDegToRad = kPi / 180.0f;

/// 实心面的顶点着色器：位置走 MVP，法向只做世界空间传递（模型矩阵为单位）
const char* const kMeshVertexShaderSource = R"GLSL(
#version 330 core

layout(location = 0) in vec3 aPosition;
layout(location = 1) in vec3 aNormal;

uniform mat4 uMvp;

out vec3 vNormal;

void main()
{
    gl_Position = uMvp * vec4(aPosition, 1.0);
    vNormal = aNormal;
}
)GLSL";

/// 实心面的片元着色器：单方向光 + 环境光，按法向做平面着色
const char* const kMeshFragmentShaderSource = R"GLSL(
#version 330 core

in vec3 vNormal;

uniform vec3  uColor;
uniform vec3  uLightDirection;
uniform float uAmbient;

out vec4 FragColor;

void main()
{
    vec3 n = normalize(vNormal);
    vec3 l = normalize(uLightDirection);

    // 背面（法向背离光源）只留环境光，避免整面全黑
    float diffuse = max(abs(dot(n, l)), 0.0);

    vec3 color = uColor * (uAmbient + (1.0 - uAmbient) * diffuse);

    FragColor = vec4(color, 1.0);
}
)GLSL";

/// 轨道相机俯仰角限制，避免视线与上方向平行导致观察矩阵退化
constexpr float kMinPitchDeg = -85.0f;
constexpr float kMaxPitchDeg = 85.0f;

/// 创建顶点数组对象与顶点缓冲，并把位置属性绑到 location 0
void CreateBuffer(const BpxNsVisual::GlFunctions& gl,
                  BpxNsVisual::GlUint& vao,
                  BpxNsVisual::GlUint& vbo,
                  const std::vector<float>& positions)
{
    gl.GenVertexArrays(1, &vao);
    gl.GenBuffers(1, &vbo);

    gl.BindVertexArray(vao);
    gl.BindBuffer(BpxNsVisual::GL_ARRAY_BUFFER, vbo);

    const BpxNsVisual::GlSizeiptr bytes = static_cast<BpxNsVisual::GlSizeiptr>(positions.size() * sizeof(float));
    gl.BufferData(BpxNsVisual::GL_ARRAY_BUFFER, bytes,
                  positions.empty() ? nullptr : positions.data(),
                  BpxNsVisual::GL_STATIC_DRAW);

    gl.EnableVertexAttribArray(0);
    gl.VertexAttribPointer(0, 3, BpxNsVisual::GL_FLOAT, BpxNsVisual::GL_FALSE,
                           3 * static_cast<BpxNsVisual::GlSizei>(sizeof(float)), nullptr);

    gl.BindVertexArray(0);
    gl.BindBuffer(BpxNsVisual::GL_ARRAY_BUFFER, 0);
}

/// 释放一组顶点数组对象与缓冲
void DestroyBuffer(const BpxNsVisual::GlFunctions& gl, BpxNsVisual::GlUint& vao, BpxNsVisual::GlUint& vbo)
{
    if (vbo != 0)
    {
        gl.DeleteBuffers(1, &vbo);
        vbo = 0;
    }

    if (vao != 0)
    {
        gl.DeleteVertexArrays(1, &vao);
        vao = 0;
    }
}

/// 创建带「位置 + 法向」两个属性的 VAO：位置在 location 0，法向在 location 1
void CreateMeshBuffer(const BpxNsVisual::GlFunctions& gl,
                      BpxNsVisual::GlUint& vao,
                      BpxNsVisual::GlUint& positionVbo,
                      BpxNsVisual::GlUint& normalVbo,
                      const std::vector<float>& positions,
                      const std::vector<float>& normals)
{
    gl.GenVertexArrays(1, &vao);
    gl.GenBuffers(1, &positionVbo);
    gl.GenBuffers(1, &normalVbo);

    gl.BindVertexArray(vao);

    gl.BindBuffer(BpxNsVisual::GL_ARRAY_BUFFER, positionVbo);
    gl.BufferData(BpxNsVisual::GL_ARRAY_BUFFER,
                  static_cast<BpxNsVisual::GlSizeiptr>(positions.size() * sizeof(float)),
                  positions.empty() ? nullptr : positions.data(),
                  BpxNsVisual::GL_STATIC_DRAW);
    gl.EnableVertexAttribArray(0);
    gl.VertexAttribPointer(0, 3, BpxNsVisual::GL_FLOAT, BpxNsVisual::GL_FALSE,
                           3 * static_cast<BpxNsVisual::GlSizei>(sizeof(float)), nullptr);

    gl.BindBuffer(BpxNsVisual::GL_ARRAY_BUFFER, normalVbo);
    gl.BufferData(BpxNsVisual::GL_ARRAY_BUFFER,
                  static_cast<BpxNsVisual::GlSizeiptr>(normals.size() * sizeof(float)),
                  normals.empty() ? nullptr : normals.data(),
                  BpxNsVisual::GL_STATIC_DRAW);
    gl.EnableVertexAttribArray(1);
    gl.VertexAttribPointer(1, 3, BpxNsVisual::GL_FLOAT, BpxNsVisual::GL_FALSE,
                           3 * static_cast<BpxNsVisual::GlSizei>(sizeof(float)), nullptr);

    gl.BindVertexArray(0);
    gl.BindBuffer(BpxNsVisual::GL_ARRAY_BUFFER, 0);
}

}  // namespace

struct BpxViewer::Impl
{
    BpxViewerOptions Options;
    BpxGlContext Context;
    BpxShaderProgram Program;
    BpxShaderProgram MeshProgram;

    BpxNsVisual::GlUint LineVao = 0;
    BpxNsVisual::GlUint LineVbo = 0;
    BpxNsVisual::GlUint PointVao = 0;
    BpxNsVisual::GlUint PointVbo = 0;

    BpxNsVisual::GlUint MeshVao = 0;
    BpxNsVisual::GlUint MeshPositionVbo = 0;
    BpxNsVisual::GlUint MeshNormalVbo = 0;

    int LineVertexCount = 0;
    int PointVertexCount = 0;
    int MeshVertexCount = 0;

    BpxVec3f Target = BpxVec3f(0.0f, 0.0f, 0.0f);
    float Yaw = -35.0f;
    float Pitch = 22.0f;
    float Distance = 10.0f;
    float SceneRadius = 1.0f;

    bool Dragging = false;
    double LastCursorX = 0.0;
    double LastCursorY = 0.0;
    bool HasCursorBaseline = false;

    explicit Impl(const BpxViewerOptions& options) :
        Options(options),
        Context(options.Context),
        Program(Context.Functions(), kVertexShaderSource, kFragmentShaderSource),
        MeshProgram(Context.Functions(), kMeshVertexShaderSource, kMeshFragmentShaderSource)
    {
    }
};

BpxViewer::BpxViewer(const BpxViewerOptions& options) : m_Impl(new Impl(options))
{
    // 交互只改相机标量，不触碰场景数据，回调保持无分配
    m_Impl->Context.SetMouseButtonHandler(
        [this](int button, bool pressed, int)
        {
            if (button != GLFW_MOUSE_BUTTON_LEFT)
            {
                return;
            }

            m_Impl->Dragging = pressed;
            m_Impl->HasCursorBaseline = false;
        });

    m_Impl->Context.SetCursorHandler(
        [this](double x, double y)
        {
            if (!m_Impl->Dragging)
            {
                return;
            }

            if (!m_Impl->HasCursorBaseline)
            {
                // 起拖的第一帧只记录基准，避免把绝对坐标当成位移
                m_Impl->LastCursorX = x;
                m_Impl->LastCursorY = y;
                m_Impl->HasCursorBaseline = true;
                return;
            }

            const float deltaX = static_cast<float>(x - m_Impl->LastCursorX);
            const float deltaY = static_cast<float>(y - m_Impl->LastCursorY);

            m_Impl->LastCursorX = x;
            m_Impl->LastCursorY = y;

            // 模型跟手：向右拖，模型右转，等价于相机绕 +Y 往左走，因此 yaw 取负增量
            // 竖直方向保持原符号：向下拖 = 相机抬高、俯视模型，视觉上模型随手往下翻
            m_Impl->Yaw -= deltaX * 0.35f;
            m_Impl->Pitch += deltaY * 0.35f;
            m_Impl->Pitch = std::max(kMinPitchDeg, std::min(kMaxPitchDeg, m_Impl->Pitch));
        });

    m_Impl->Context.SetScrollHandler(
        [this](double yOffset)
        {
            const float factor = static_cast<float>(std::exp(-yOffset * 0.12));

            m_Impl->Distance *= factor;
            m_Impl->Distance = std::max(m_Impl->SceneRadius * 0.05f,
                                        std::min(m_Impl->SceneRadius * 200.0f, m_Impl->Distance));
        });

    m_Impl->Context.SetKeyHandler(
        [this](int key, bool pressed, bool)
        {
            if (pressed && key == GLFW_KEY_ESCAPE)
            {
                m_Impl->Context.RequestClose();
            }
        });
}

BpxViewer::~BpxViewer()
{
    const BpxNsVisual::GlFunctions& gl = m_Impl->Context.Functions();

    DestroyBuffer(gl, m_Impl->LineVao, m_Impl->LineVbo);
    DestroyBuffer(gl, m_Impl->PointVao, m_Impl->PointVbo);

    if (m_Impl->MeshNormalVbo != 0)
    {
        gl.DeleteBuffers(1, &m_Impl->MeshNormalVbo);
        m_Impl->MeshNormalVbo = 0;
    }

    DestroyBuffer(gl, m_Impl->MeshVao, m_Impl->MeshPositionVbo);
}

void BpxViewer::UploadShape(const BpxVShape& shape)
{
    const BpxNsVisual::GlFunctions& gl = m_Impl->Context.Functions();

    DestroyBuffer(gl, m_Impl->LineVao, m_Impl->LineVbo);
    DestroyBuffer(gl, m_Impl->PointVao, m_Impl->PointVbo);

    CreateBuffer(gl, m_Impl->LineVao, m_Impl->LineVbo, shape.LinePositions());
    CreateBuffer(gl, m_Impl->PointVao, m_Impl->PointVbo, shape.PointPositions());

    m_Impl->LineVertexCount = static_cast<int>(shape.LineVertexCount());
    m_Impl->PointVertexCount = static_cast<int>(shape.PointVertexCount());
    m_Impl->Target = shape.Center();
    m_Impl->SceneRadius = shape.Radius();

    if (m_Impl->MeshNormalVbo != 0)
    {
        gl.DeleteBuffers(1, &m_Impl->MeshNormalVbo);
        m_Impl->MeshNormalVbo = 0;
    }

    DestroyBuffer(gl, m_Impl->MeshVao, m_Impl->MeshPositionVbo);

    CreateMeshBuffer(gl,
                     m_Impl->MeshVao,
                     m_Impl->MeshPositionVbo,
                     m_Impl->MeshNormalVbo,
                     shape.Mesh().Positions(),
                     shape.Mesh().Normals());

    m_Impl->MeshVertexCount = static_cast<int>(shape.Mesh().VertexCount());

    // 取景以整体包围盒为准，面与线用同一套半径，缩放时不会跳变
    ResetCamera();
}

BpxMat4 BpxViewer::ComputeMvp() const
{
    const float pitchRadians = m_Impl->Pitch * kDegToRad;
    const float yawRadians = m_Impl->Yaw * kDegToRad;

    // 球面坐标转相机位置：以目标点为球心，距离由滚轮控制
    const BpxVec3f offset(std::cos(pitchRadians) * std::sin(yawRadians),
                          std::sin(pitchRadians),
                          std::cos(pitchRadians) * std::cos(yawRadians));

    const BpxVec3f eye = m_Impl->Target + offset * m_Impl->Distance;

    const float radius = m_Impl->SceneRadius;
    const float nearPlane = std::max(0.01f, m_Impl->Distance - radius * 3.0f);
    const float farPlane = m_Impl->Distance + radius * 6.0f;

    const int width = m_Impl->Context.FramebufferWidth();
    const int height = m_Impl->Context.FramebufferHeight();
    const float aspect = (height > 0) ? static_cast<float>(width) / static_cast<float>(height) : 1.0f;

    const BpxMat4 view = BpxLookAt(eye, m_Impl->Target, BpxVec3f(0.0f, 1.0f, 0.0f));
    const BpxMat4 projection = BpxPerspective(m_Impl->Options.FieldOfView * kDegToRad,
                                              aspect, nearPlane, farPlane);

    return projection * view;
}

void BpxViewer::DrawScene(bool withMesh)
{
    const BpxNsVisual::GlFunctions& gl = m_Impl->Context.Functions();

    const int width = m_Impl->Context.FramebufferWidth();
    const int height = m_Impl->Context.FramebufferHeight();

    if (width <= 0 || height <= 0)
    {
        // 窗口最小化时直接跳过整帧，避免除零与空视口
        return;
    }

    gl.Viewport(0, 0, width, height);
    gl.ClearColor(m_Impl->Options.Background.X, m_Impl->Options.Background.Y,
                  m_Impl->Options.Background.Z, 1.0f);
    gl.Clear(BpxNsVisual::GL_COLOR_BUFFER_BIT | BpxNsVisual::GL_DEPTH_BUFFER_BIT);

    const bool drawFaces = withMesh && m_Impl->Options.DrawSolidFaces && m_Impl->MeshVertexCount > 0;

    const BpxMat4 mvp = ComputeMvp();

    // 有面时开深度测试：面之间互相遮挡才有实体的立体感
    if (drawFaces)
    {
        gl.Enable(BpxNsVisual::GL_DEPTH_TEST);
        gl.DepthFunc(BpxNsVisual::GL_LEQUAL);

        // 把面往后推一点，让随后画的边线不被面的深度压掉（否则边界会闪烁）
        gl.Enable(BpxNsVisual::GL_POLYGON_OFFSET_FILL);
        gl.PolygonOffset(1.0f, 2.0f);

        m_Impl->MeshProgram.Use();
        m_Impl->MeshProgram.SetMatrix4("uMvp", mvp);
        m_Impl->MeshProgram.SetVec3("uColor", m_Impl->Options.FaceColor.X,
                                    m_Impl->Options.FaceColor.Y, m_Impl->Options.FaceColor.Z);
        m_Impl->MeshProgram.SetVec3("uLightDirection", m_Impl->Options.LightDirection.X,
                                    m_Impl->Options.LightDirection.Y,
                                    m_Impl->Options.LightDirection.Z);
        m_Impl->MeshProgram.SetFloat("uAmbient", m_Impl->Options.AmbientStrength);

        gl.BindVertexArray(m_Impl->MeshVao);
        gl.DrawArrays(BpxNsVisual::GL_TRIANGLES, 0, m_Impl->MeshVertexCount);

        gl.Disable(BpxNsVisual::GL_POLYGON_OFFSET_FILL);
    }

    m_Impl->Program.Use();
    m_Impl->Program.SetMatrix4("uMvp", mvp);

    const bool drawLines = (!drawFaces) || m_Impl->Options.DrawWireframe;

    if (drawLines && m_Impl->LineVertexCount > 0)
    {
        m_Impl->Program.SetVec3("uColor", m_Impl->Options.EdgeColor.X,
                                m_Impl->Options.EdgeColor.Y, m_Impl->Options.EdgeColor.Z);

        gl.BindVertexArray(m_Impl->LineVao);
        gl.DrawArrays(BpxNsVisual::GL_LINES, 0, m_Impl->LineVertexCount);
    }

    if (m_Impl->Options.DrawVertices && m_Impl->PointVertexCount > 0)
    {
        gl.Enable(BpxNsVisual::GL_PROGRAM_POINT_SIZE);

        m_Impl->Program.SetVec3("uColor", m_Impl->Options.VertexColor.X,
                                m_Impl->Options.VertexColor.Y, m_Impl->Options.VertexColor.Z);
        m_Impl->Program.SetFloat("uPointSize", m_Impl->Options.VertexPointSize);

        gl.BindVertexArray(m_Impl->PointVao);
        gl.DrawArrays(BpxNsVisual::GL_POINTS, 0, m_Impl->PointVertexCount);

        gl.Disable(BpxNsVisual::GL_PROGRAM_POINT_SIZE);
    }

    gl.BindVertexArray(0);

    if (drawFaces)
    {
        // 关掉深度测试，保持与线框模式一致的后续帧状态
        gl.Disable(BpxNsVisual::GL_DEPTH_TEST);
    }
}

void BpxViewer::Display(const BpxVShape& shape)
{
    UploadShape(shape);

    const bool withMesh = shape.Mesh().HasGeometry();

    while (!m_Impl->Context.ShouldClose())
    {
        m_Impl->Context.PollEvents();

        DrawScene(withMesh);

        m_Impl->Context.SwapBuffers();
    }
}

void BpxViewer::RenderFrame(const BpxVShape& shape)
{
    UploadShape(shape);

    DrawScene(shape.Mesh().HasGeometry());
}

const BpxGlContext& BpxViewer::Context() const
{
    return m_Impl->Context;
}

std::string BpxViewer::DriverInfo() const
{
    return m_Impl->Context.DriverInfo();
}

void BpxViewer::ResetCamera()
{
    const float fovRadians = m_Impl->Options.FieldOfView * kDegToRad;
    const float halfTan = std::tan(std::max(1.0f, fovRadians) * 0.5f);

    m_Impl->Distance = m_Impl->SceneRadius / halfTan * m_Impl->Options.FitMargin;
}
}  // namespace BpxNsVisual

