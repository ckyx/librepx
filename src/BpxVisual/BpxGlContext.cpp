/**
 * @file    BpxGlContext.cpp
 * @brief   BpxGlContext 的实现，第三方类型全部收在这个翻译单元里
 */
#include "BpxGlContext.h"

// 阻止 GLFW 拉入系统 GL 头文件：GL_ 开头的宏会把本模块自有的常量名展开成数字，
// 这里只需要 GLFW 的窗口与上下文接口，GL 入口点统一走 glfwGetProcAddress。
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>

#include <stdexcept>
#include "BpxNs.h"

namespace BpxNsVisual
{

namespace
{

/// GLFW 全局初始化计数，最后一个上下文销毁时才终止 GLFW
int g_ContextCount = 0;

/// 最近一次 GLFW 错误，供异常信息拼装
std::string g_LastGlfwError;

void OnGlfwError(int code, const char* description)
{
    g_LastGlfwError = std::string("GLFW error ") + std::to_string(code) + ": " +
                      (description == nullptr ? "unknown" : description);
}

/// 把上下文与窗口绑成一对，回调里回取
struct WindowHandles
{
    GLFWwindow* Window = nullptr;
    BpxMouseButtonHandler MouseButton;
    BpxCursorHandler Cursor;
    BpxScrollHandler Scroll;
    BpxKeyHandler Key;
};

}  // namespace

struct BpxGlContext::Impl
{
    GLFWwindow* Window = nullptr;
    WindowHandles Handles;
    BpxNsVisual::GlFunctions Functions;
    std::string DriverInfo;
};

BpxGlContext::BpxGlContext(const BpxGlContextOptions& options) : m_Impl(new Impl())
{
    glfwSetErrorCallback(OnGlfwError);

    if (glfwInit() == GLFW_FALSE)
    {
        throw std::runtime_error("BpxGlContext: glfwInit failed. " + g_LastGlfwError);
    }

    ++g_ContextCount;

    // 3.3 core 与 forward compatible 是现代管线的通行组合
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, options.MajorVersion);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, options.MinorVersion);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);
    glfwWindowHint(GLFW_SAMPLES, options.SampleCount);
    glfwWindowHint(GLFW_VISIBLE, options.Visible ? GLFW_TRUE : GLFW_FALSE);

    m_Impl->Window = glfwCreateWindow(options.Width, options.Height, options.Title.c_str(),
                                      nullptr, nullptr);

    if (m_Impl->Window == nullptr)
    {
        glfwTerminate();
        --g_ContextCount;
        throw std::runtime_error("BpxGlContext: window creation failed. " + g_LastGlfwError);
    }

    glfwMakeContextCurrent(m_Impl->Window);
    glfwSwapInterval(1);

    // glfwGetProcAddress 返回 GLFWglproc，即无参函数指针；
    // 这里转成 void 指针查询签名，只用于把地址交给 reinterpret_cast 填充函数表。
    using ProcAddressFn = void* (*)(const char*);
    ProcAddressFn loader = reinterpret_cast<ProcAddressFn>(glfwGetProcAddress);

    std::string loadError;

    if (!m_Impl->Functions.Load(loader, loadError))
    {
        glfwDestroyWindow(m_Impl->Window);
        glfwTerminate();
        --g_ContextCount;
        throw std::runtime_error(loadError);
    }

    const BpxNsVisual::GlFunctions& gl = m_Impl->Functions;
    m_Impl->DriverInfo = std::string(gl.GetString(BpxNsVisual::GL_VENDOR)) + " / " +
                         gl.GetString(BpxNsVisual::GL_RENDERER) + " / " +
                         gl.GetString(BpxNsVisual::GL_VERSION);

    m_Impl->Handles.Window = m_Impl->Window;

    // 回调统一转发到 Impl 里保存的 std::function，避免把 this 暴露给 C 回调
    glfwSetWindowUserPointer(m_Impl->Window, &m_Impl->Handles);

    glfwSetMouseButtonCallback(m_Impl->Window,
        [](GLFWwindow* window, int button, int action, int mods)
        {
            WindowHandles* handles = static_cast<WindowHandles*>(glfwGetWindowUserPointer(window));

            if (handles != nullptr && handles->MouseButton)
            {
                handles->MouseButton(button, action == GLFW_PRESS, mods);
            }
        });

    glfwSetCursorPosCallback(m_Impl->Window,
        [](GLFWwindow* window, double x, double y)
        {
            WindowHandles* handles = static_cast<WindowHandles*>(glfwGetWindowUserPointer(window));

            if (handles != nullptr && handles->Cursor)
            {
                handles->Cursor(x, y);
            }
        });

    glfwSetScrollCallback(m_Impl->Window,
        [](GLFWwindow* window, double, double yOffset)
        {
            WindowHandles* handles = static_cast<WindowHandles*>(glfwGetWindowUserPointer(window));

            if (handles != nullptr && handles->Scroll)
            {
                handles->Scroll(yOffset);
            }
        });

    glfwSetKeyCallback(m_Impl->Window,
        [](GLFWwindow* window, int key, int, int action, int)
        {
            WindowHandles* handles = static_cast<WindowHandles*>(glfwGetWindowUserPointer(window));

            if (handles == nullptr || !handles->Key)
            {
                return;
            }

            handles->Key(key, action != GLFW_RELEASE, action == GLFW_REPEAT);
        });
}

BpxGlContext::~BpxGlContext()
{
    if (m_Impl->Window != nullptr)
    {
        glfwDestroyWindow(m_Impl->Window);
        m_Impl->Window = nullptr;
        m_Impl->Handles.Window = nullptr;
    }

    --g_ContextCount;

    if (g_ContextCount <= 0)
    {
        glfwTerminate();
        g_ContextCount = 0;
    }
}

bool BpxGlContext::ShouldClose() const
{
    return glfwWindowShouldClose(m_Impl->Window) != 0;
}

void BpxGlContext::RequestClose()
{
    glfwSetWindowShouldClose(m_Impl->Window, GLFW_TRUE);
}

void BpxGlContext::PollEvents()
{
    glfwPollEvents();
}

void BpxGlContext::SwapBuffers()
{
    glfwSwapBuffers(m_Impl->Window);
}

int BpxGlContext::FramebufferWidth() const
{
    int width = 0;
    int height = 0;
    glfwGetFramebufferSize(m_Impl->Window, &width, &height);

    return width;
}

int BpxGlContext::FramebufferHeight() const
{
    int width = 0;
    int height = 0;
    glfwGetFramebufferSize(m_Impl->Window, &width, &height);

    return height;
}

int BpxGlContext::WindowWidth() const
{
    int width = 0;
    int height = 0;
    glfwGetWindowSize(m_Impl->Window, &width, &height);

    return width;
}

int BpxGlContext::WindowHeight() const
{
    int width = 0;
    int height = 0;
    glfwGetWindowSize(m_Impl->Window, &width, &height);

    return height;
}

void BpxGlContext::MakeCurrent()
{
    glfwMakeContextCurrent(m_Impl->Window);
}

const BpxNsVisual::GlFunctions& BpxGlContext::Functions() const
{
    return m_Impl->Functions;
}

std::string BpxGlContext::DriverInfo() const
{
    return m_Impl->DriverInfo;
}

void BpxGlContext::SetMouseButtonHandler(BpxMouseButtonHandler handler)
{
    m_Impl->Handles.MouseButton = std::move(handler);
}

void BpxGlContext::SetCursorHandler(BpxCursorHandler handler)
{
    m_Impl->Handles.Cursor = std::move(handler);
}

void BpxGlContext::SetScrollHandler(BpxScrollHandler handler)
{
    m_Impl->Handles.Scroll = std::move(handler);
}

void BpxGlContext::SetKeyHandler(BpxKeyHandler handler)
{
    m_Impl->Handles.Key = std::move(handler);
}
}  // namespace BpxNsVisual

