/**
 * @file    BpxGlContext.h
 * @brief   现代 OpenGL 上下文封装，隐藏窗口系统细节
 * @ingroup GLViewer
 *
 * @details
 *   本类是 GLViewer 里唯一接触窗口系统的位置。对外只暴露四件事：
 *   事件轮询、缓冲交换、绘制区尺寸、GL 入口点函数表。
 *   头文件不包含 GLFW 或 GL 的任何头文件，实现细节全部收在 .cpp 的 Impl 结构中，
 *   因此可视化的公开接口不会把第三方宏泄漏给调用方。
 *
 * @par 生命周期
 *   构造即创建窗口与 3.3 core 上下文并加载入口点，失败时抛出 std::exception。
 *   析构按顺序销毁窗口并释放 GLFW 引用计数，最后一个上下文销毁时关闭 GLFW。
 *
 * @par 线程安全
 *   窗口与上下文只能在创建它的线程使用，本类不做跨线程保护。
 */
#ifndef BPX_GLVIEWER_CONTEXT_H_INCLUDED
#define BPX_GLVIEWER_CONTEXT_H_INCLUDED

#include "BpxGlFunctions.h"

#include <functional>
#include <memory>
#include <string>
#include "BpxNs.h"

namespace BpxNsVisual
{

/// 创建上下文时的参数集合
struct BpxGlContextOptions
{
    int Width         = 1280;                     ///< 窗口宽度，单位像素
    int Height        = 800;                      ///< 窗口高度，单位像素
    std::string Title = "BPX Shape Viewer";       ///< 窗口标题
    int MajorVersion  = 3;                        ///< 请求的 GL 主版本
    int MinorVersion  = 3;                        ///< 请求的 GL 次版本
    int SampleCount   = 4;                        ///< 多重采样数，0 表示关闭
    bool Visible      = true;                     ///< 是否显示窗口，便于离屏与自动化场景
};

/// 鼠标按键回调参数：button 为 GLFW 按键号，pressed 表示按下，mods 为修饰键位掩码
using BpxMouseButtonHandler = std::function<void(int button, bool pressed, int mods)>;

/// 光标位置回调参数：单位为窗口坐标像素，原点在左上角
using BpxCursorHandler = std::function<void(double x, double y)>;

/// 滚轮回调参数：YOffset 为正表示前滚，通常解释为放大
using BpxScrollHandler = std::function<void(double yOffset)>;

/// 键盘回调参数：key 为 GLFW 键码，pressed 表示按下，repeat 表示按住重复
using BpxKeyHandler = std::function<void(int key, bool pressed, bool repeat)>;

class BpxGlContext final
{
public:
    /**
     * @brief 创建窗口与 GL 上下文并加载入口点
     * @throw std::runtime_error 窗口系统初始化失败、上下文创建失败或入口点缺失
     */
    explicit BpxGlContext(const BpxGlContextOptions& options = BpxGlContextOptions());
    ~BpxGlContext();

    // 禁止复制与移动，窗口句柄与上下文都是唯一资源
    BpxGlContext(const BpxGlContext&) = delete;
    BpxGlContext& operator=(const BpxGlContext&) = delete;
    BpxGlContext(BpxGlContext&&) = delete;
    BpxGlContext& operator=(BpxGlContext&&) = delete;

    /// 用户是否请求关闭窗口
    bool ShouldClose() const;

    /// 主动请求关闭，供外部脚本或单帧渲染后退出
    void RequestClose();

    /// 处理挂起事件，包括回调与窗口尺寸变化
    void PollEvents();

    /// 交换前后缓冲
    void SwapBuffers();

    /// 绘制区宽度，单位像素，已考虑高分屏缩放
    int FramebufferWidth() const;

    /// 绘制区高度，单位像素，已考虑高分屏缩放
    int FramebufferHeight() const;

    /// 窗口逻辑宽度，单位像素；光标坐标以该尺寸为基准
    int WindowWidth() const;

    /// 窗口逻辑高度，单位像素
    int WindowHeight() const;

    /// 显式设为当前上下文，多窗口场景下使用
    void MakeCurrent();

    /// 现代 GL 入口点函数表，加载成功后才可调用
    const BpxNsVisual::GlFunctions& Functions() const;

    /// 驱动与版本信息，格式为厂商 / 渲染器 / 版本，用于日志与排障
    std::string DriverInfo() const;

    void SetMouseButtonHandler(BpxMouseButtonHandler handler);
    void SetCursorHandler(BpxCursorHandler handler);
    void SetScrollHandler(BpxScrollHandler handler);
    void SetKeyHandler(BpxKeyHandler handler);

private:
    struct Impl;
    std::unique_ptr<Impl> m_Impl;
};

}  // namespace BpxNsVisual
#endif // BPX_GLVIEWER_CONTEXT_H_INCLUDED
