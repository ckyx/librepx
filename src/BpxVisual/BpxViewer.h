/**
 * @file    BpxViewer.h
 * @brief   基于现代 OpenGL 的 BREP 查看器
 * @ingroup GLViewer
 *
 * @details
 *   显示 BpxVShape 收集好的数据：边按参数域采样成折线，顶点画成方点，
 *   面则按三角网格做明暗着色。相机为轨道式，左键拖动旋转，滚轮缩放，Esc 关闭窗口。
 *
 *   内部固定使用 3.3 core 管线：两个程序对象、四个顶点数组对象，
 *   没有固定管线调用，也没有立即模式。
 *
 * @par 使用方式
 *   BpxViewer 构造即创建窗口，Display 进入事件循环并阻塞到窗口关闭。
 *   需要离屏或逐帧控制时用 RenderFrame，自行负责交换缓冲。
 *
 * @code
 *   BpxViewer viewer;
 *   BpxVShape shape(&solid);        // 顶点/边/环/面/壳/体都可以
 *   viewer.Display(shape);
 * @endcode
 *
 * @par 线程安全
 *   必须在创建上下文的同一线程调用，不支持跨线程绘制。
 */
#ifndef BPX_GLVIEWER_VIEWER_H_INCLUDED
#define BPX_GLVIEWER_VIEWER_H_INCLUDED

#include "BpxGlContext.h"
#include "BpxMat4.h"
#include "BpxVShape.h"

#include <memory>
#include <string>
#include "BpxNs.h"

namespace BpxNsVisual
{

/// 查看器外观与交互参数
struct BpxViewerOptions
{
    BpxGlContextOptions Context;                                  ///< 窗口与上下文参数
    BpxVec3f Background   = BpxVec3f(0.09f, 0.10f, 0.12f);       ///< 背景色，线性空间取值
    BpxVec3f EdgeColor    = BpxVec3f(0.95f, 0.62f, 0.15f);        ///< 边的显示颜色
    BpxVec3f VertexColor  = BpxVec3f(0.35f, 0.72f, 0.95f);        ///< 顶点的显示颜色
    float FieldOfView     = 45.0f;                                ///< 垂直视场角，单位度
    float VertexPointSize = 7.0f;                                 ///< 顶点方形点边长，单位像素
    float FitMargin       = 1.35f;                                ///< 自动取景留白系数，值越大视野越宽
    bool DrawVertices     = true;                                 ///< 是否绘制顶点
    BpxVec3f FaceColor    = BpxVec3f(0.78f, 0.80f, 0.84f);        ///< 面的基色，按法向做明暗
    BpxVec3f LightDirection = BpxVec3f(0.35f, 0.78f, 0.52f);      ///< 平行光方向（世界空间，内部归一化）
    float AmbientStrength = 0.35f;                                ///< 环境光占比，0 表示纯方向光
    bool DrawSolidFaces   = true;                                 ///< 传入三角网格时是否绘制实心面
    bool DrawWireframe    = true;                                 ///< 绘面时是否仍叠加边线
};

class BpxViewer final
{
public:
    /**
     * @brief 创建窗口并准备渲染资源
     * @param options 外观与上下文参数
     * @throw std::runtime_error 上下文创建或着色器编译失败
     */
    explicit BpxViewer(const BpxViewerOptions& options = BpxViewerOptions());
    ~BpxViewer();

    BpxViewer(const BpxViewer&) = delete;
    BpxViewer& operator=(const BpxViewer&) = delete;
    BpxViewer(BpxViewer&&) = delete;
    BpxViewer& operator=(BpxViewer&&) = delete;

    /**
     * @brief 上传形状数据并进入渲染循环，直到窗口被关闭
     * @param shape 形状的可视化数据，只在调用期间读取（内存已在构造时复制）
     * @note  本函数阻塞，期间持续处理输入与重绘
     */
    void Display(const BpxVShape& shape);

    /**
     * @brief 绘制一帧，不交换缓冲
     * @param shape 形状的可视化数据
     * @note  适合离屏渲染、自动化截图与逐帧驱动
     */
    void RenderFrame(const BpxVShape& shape);

    /// 当前上下文，便于读取帧缓冲尺寸或驱动信息
    const BpxGlContext& Context() const;

    /// 驱动信息文本，格式为厂商 / 渲染器 / 版本
    std::string DriverInfo() const;

    /// 恢复自动取景，等价于重新计算相机距离
    void ResetCamera();

private:
    struct Impl;

    BpxMat4 ComputeMvp() const;
    void UploadShape(const BpxVShape& shape);
    void DrawScene(bool withMesh);

    std::unique_ptr<Impl> m_Impl;
};

}  // namespace BpxNsVisual
#endif // BPX_GLVIEWER_VIEWER_H_INCLUDED
