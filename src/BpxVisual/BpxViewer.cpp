/**
 * @file    BpxViewer.cpp
 * @brief   形状查看器实现，现代 GL 管线的最小组件组合
 */
#include "BpxViewer.h"

#include "BpxOrbitCamera.h"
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

/// 当前按下的鼠标键决定拖动时做什么
enum class DragMode
{
    None,   ///< 未拖动
    Orbit,  ///< 左键：绕屏幕轴旋转
    Pan,    ///< 中键：沿屏幕平面平移
    Zoom,   ///< 右键：以光标为锚点缩放
};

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

    // 相机状态与交互数学都在 BpxOrbitCamera 里，Impl 只保留取景所需的数据
    BpxOrbitCamera Camera;
    BpxVec3f SceneCenter = BpxVec3f(0.0f, 0.0f, 0.0f);
    float SceneRadius = 1.0f;

    DragMode Mode = DragMode::None;
    double LastCursorX = 0.0;
    double LastCursorY = 0.0;
    bool HasCursorBaseline = false;

    // 最近一次光标位置（窗口坐标），滚轮缩放要用它作为锚点
    double CursorX = 0.0;
    double CursorY = 0.0;

    BpxCursorHandler MouseMove;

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
    // 未收到任何移动事件前，滚轮锚点默认落在视口中心，避免锚到左上角
    m_Impl->CursorX = m_Impl->Context.WindowWidth() * 0.5;
    m_Impl->CursorY = m_Impl->Context.WindowHeight() * 0.5;

    // 交互只改相机标量，不触碰场景数据，回调保持无分配
    m_Impl->Context.SetMouseButtonHandler(
        [this](int button, bool pressed, int)
        {
            DragMode mode = DragMode::None;

            switch (button)
            {
                case GLFW_MOUSE_BUTTON_LEFT:
                    mode = DragMode::Orbit;
                    break;
                case GLFW_MOUSE_BUTTON_MIDDLE:
                    mode = DragMode::Pan;
                    break;
                case GLFW_MOUSE_BUTTON_RIGHT:
                    mode = DragMode::Zoom;
                    break;
                default:
                    return;
            }

            // 松开按键即结束拖动；换键时重新取基准，避免跨键的坐标跳变被当成位移
            m_Impl->Mode = pressed ? mode : DragMode::None;
            m_Impl->HasCursorBaseline = false;
        });

    m_Impl->Context.SetCursorHandler(
        [this](double x, double y)
        {
            m_Impl->CursorX = x;
            m_Impl->CursorY = y;

            if (m_Impl->Mode != DragMode::None)
            {
                if (!m_Impl->HasCursorBaseline)
                {
                    // 起拖的第一帧只记录基准，避免把绝对坐标当成位移
                    m_Impl->LastCursorX = x;
                    m_Impl->LastCursorY = y;
                    m_Impl->HasCursorBaseline = true;
                }
                else
                {
                    const float deltaX = static_cast<float>(x - m_Impl->LastCursorX);
                    const float deltaY = static_cast<float>(y - m_Impl->LastCursorY);

                    m_Impl->LastCursorX = x;
                    m_Impl->LastCursorY = y;

                    switch (m_Impl->Mode)
                    {
                        case DragMode::Orbit:
                            m_Impl->Camera.Orbit(deltaX, deltaY);
                            break;
                        case DragMode::Pan:
                            m_Impl->Camera.Pan(deltaX, deltaY,
                                               static_cast<float>(m_Impl->Context.WindowHeight()));
                            break;
                        case DragMode::Zoom:
                            // 向上拖放大、向下拖缩小；以光标为锚点，指着的那处不动
                            ZoomAtCursor(static_cast<float>(std::exp(deltaY * 0.01f)));
                            break;
                        default:
                            break;
                    }
                }
            }

            // 移动事件与拖拽状态无关：拾取、状态栏提示都靠它拿到实时坐标
            if (m_Impl->MouseMove)
            {
                m_Impl->MouseMove(x, y);
            }
        });

    m_Impl->Context.SetScrollHandler(
        [this](double yOffset)
        {
            const float factor = static_cast<float>(std::exp(-yOffset * 0.12));

            // 缩放锚在光标处：光标指着的那一点在屏幕上保持不动
            ZoomAtCursor(factor);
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
    m_Impl->SceneCenter = shape.Center();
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
    const int width = m_Impl->Context.FramebufferWidth();
    const int height = m_Impl->Context.FramebufferHeight();
    const float aspect = (height > 0) ? static_cast<float>(width) / static_cast<float>(height) : 1.0f;

    // up 由相机按 yaw/pitch 现算，俯仰自由时也不会与视线平行
    const BpxMat4 view = BpxLookAt(m_Impl->Camera.Eye(), m_Impl->Camera.Target(),
                                   m_Impl->Camera.Up());
    const BpxMat4 projection = BpxPerspective(m_Impl->Options.FieldOfView * kDegToRad,
                                              aspect, m_Impl->Camera.NearPlane(),
                                              m_Impl->Camera.FarPlane());

    return projection * view;
}

void BpxViewer::DrawScene(const BpxVProperty& property)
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

    const bool drawFaces = property.ShowFaces() && m_Impl->MeshVertexCount > 0;
    const bool drawMeshLines = property.ShowMeshLines() && m_Impl->MeshVertexCount > 0;
    const bool drawLines = property.ShowLines() && m_Impl->LineVertexCount > 0;
    const bool drawPoints = property.ShowVertices() && m_Impl->PointVertexCount > 0;

    const bool depthTest = drawFaces || drawMeshLines;
    const BpxMat4 mvp = ComputeMvp();

    if (depthTest)
    {
        // 面与网格线之间要互相遮挡，否则网格线会穿到背面
        gl.Enable(BpxNsVisual::GL_DEPTH_TEST);
        gl.DepthFunc(BpxNsVisual::GL_LEQUAL);
    }

    if (drawFaces)
    {
        // 把面往后推一点，让随后画的边线不被面的深度压掉（否则边界会闪烁）
        gl.Enable(BpxNsVisual::GL_POLYGON_OFFSET_FILL);
        gl.PolygonOffset(1.0f, 2.0f);

        m_Impl->MeshProgram.Use();
        m_Impl->MeshProgram.SetMatrix4("uMvp", mvp);
        m_Impl->MeshProgram.SetVec3("uColor", property.FaceColor().X,
                                    property.FaceColor().Y, property.FaceColor().Z);
        m_Impl->MeshProgram.SetVec3("uLightDirection", m_Impl->Options.LightDirection.X,
                                    m_Impl->Options.LightDirection.Y,
                                    m_Impl->Options.LightDirection.Z);
        m_Impl->MeshProgram.SetFloat("uAmbient", m_Impl->Options.AmbientStrength);

        gl.BindVertexArray(m_Impl->MeshVao);
        gl.DrawArrays(BpxNsVisual::GL_TRIANGLES, 0, m_Impl->MeshVertexCount);

        gl.Disable(BpxNsVisual::GL_POLYGON_OFFSET_FILL);
    }

    // 折线/网格线/顶点共用一个纯色程序，颜色与点大小走 uniform
    if (drawMeshLines || drawLines || drawPoints)
    {
        m_Impl->Program.Use();
        m_Impl->Program.SetMatrix4("uMvp", mvp);
    }

    if (drawMeshLines)
    {
        // 三角网格线：用同一个网格 VAO 以多边形线框模式重画一遍
        m_Impl->Program.SetVec3("uColor", property.MeshLineColor().X,
                                property.MeshLineColor().Y, property.MeshLineColor().Z);

        gl.PolygonMode(BpxNsVisual::GL_FRONT_AND_BACK, BpxNsVisual::GL_LINE);
        gl.BindVertexArray(m_Impl->MeshVao);
        gl.DrawArrays(BpxNsVisual::GL_TRIANGLES, 0, m_Impl->MeshVertexCount);
        gl.PolygonMode(BpxNsVisual::GL_FRONT_AND_BACK, BpxNsVisual::GL_FILL);
    }

    if (drawLines)
    {
        m_Impl->Program.SetVec3("uColor", property.LineColor().X,
                                property.LineColor().Y, property.LineColor().Z);

        const float lineWidth = std::max(1.0f, std::min(10.0f, property.LineWidth()));
        gl.LineWidth(lineWidth);

        gl.BindVertexArray(m_Impl->LineVao);
        gl.DrawArrays(BpxNsVisual::GL_LINES, 0, m_Impl->LineVertexCount);

        gl.LineWidth(1.0f);
    }

    if (drawPoints)
    {
        gl.Enable(BpxNsVisual::GL_PROGRAM_POINT_SIZE);

        m_Impl->Program.SetVec3("uColor", property.VertexColor().X,
                                property.VertexColor().Y, property.VertexColor().Z);
        m_Impl->Program.SetFloat("uPointSize",
                                 std::max(1.0f, std::min(64.0f, property.VertexPointSize())));

        gl.BindVertexArray(m_Impl->PointVao);
        gl.DrawArrays(BpxNsVisual::GL_POINTS, 0, m_Impl->PointVertexCount);

        gl.Disable(BpxNsVisual::GL_PROGRAM_POINT_SIZE);
    }

    gl.BindVertexArray(0);

    if (depthTest)
    {
        // 关掉深度测试，保持与线框模式一致的后续帧状态
        gl.Disable(BpxNsVisual::GL_DEPTH_TEST);
    }
}

void BpxViewer::Display(const BpxVShape& shape)
{
    UploadShape(shape);

    const BpxVProperty& property = shape.Property();

    while (!m_Impl->Context.ShouldClose())
    {
        m_Impl->Context.PollEvents();

        DrawScene(property);

        m_Impl->Context.SwapBuffers();
    }
}

void BpxViewer::RenderFrame(const BpxVShape& shape)
{
    UploadShape(shape);

    DrawScene(shape.Property());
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
    m_Impl->Camera.Fit(m_Impl->SceneCenter, m_Impl->SceneRadius,
                       m_Impl->Options.FieldOfView, m_Impl->Options.FitMargin);
}

const BpxOrbitCamera& BpxViewer::Camera() const
{
    return m_Impl->Camera;
}

bool BpxViewer::SmoothShading() const
{
    return m_Impl->Options.SmoothShading;
}

float BpxViewer::CreaseAngleDegrees() const
{
    return m_Impl->Options.CreaseAngleDegrees;
}

void BpxViewer::SetSmoothShading(bool value)
{
    m_Impl->Options.SmoothShading = value;
}

void BpxViewer::SetCreaseAngleDegrees(float degrees)
{
    m_Impl->Options.CreaseAngleDegrees =
        std::max(0.0f, std::min(180.0f, degrees));
}

void BpxViewer::ZoomAtCursor(float factor)
{
    // 光标位置换算成设备坐标：窗口逻辑尺寸与帧缓冲尺寸在高分屏下不同，
    // 前者决定光标落点，后者只决定投影宽高比
    const int windowWidth = m_Impl->Context.WindowWidth();
    const int windowHeight = m_Impl->Context.WindowHeight();
    const int framebufferWidth = m_Impl->Context.FramebufferWidth();
    const int framebufferHeight = m_Impl->Context.FramebufferHeight();

    float ndcX = 0.0f;
    float ndcY = 0.0f;
    float aspect = 1.0f;

    if (windowWidth > 0 && windowHeight > 0)
    {
        ndcX = static_cast<float>(2.0 * m_Impl->CursorX / windowWidth - 1.0);
        ndcY = static_cast<float>(1.0 - 2.0 * m_Impl->CursorY / windowHeight);
    }

    if (framebufferHeight > 0)
    {
        aspect = static_cast<float>(framebufferWidth) / static_cast<float>(framebufferHeight);
    }

    m_Impl->Camera.Zoom(factor, ndcX, ndcY, aspect);
}

void BpxViewer::SetMouseMoveHandler(BpxNsVisual::BpxCursorHandler handler)
{
    m_Impl->MouseMove = std::move(handler);
}
}  // namespace BpxNsVisual

