/**
 * @file    BpxOrbitCamera.h
 * @brief   轨道相机：屏幕轴旋转（无万向锁）、光标锚定缩放
 * @ingroup GLViewer
 *
 * @details
 *   相机状态不是"偏航角 + 俯仰角"，而是一组随视角旋转的正交标架
 *   （`Forward` / `Up`，`Right = Forward × Up`）。拖动时绕**当前屏幕轴**旋转：
 *   水平拖动绕屏幕上方向，竖直拖动绕屏幕右方向。
 *
 *   这样做的直接好处是"翻到背面也不反"：偏航绕的是世界竖直轴时，模型转到背面
 *   （俯仰越过 90°）后屏幕上下已经颠倒，同一个拖动方向看起来反了。绕屏幕轴旋转
 *   时，水平拖动对 `Forward` 的位移恒为 `+Right`，与视角无关，手感始终一致。
 *
 *   竖直拖动绕屏幕右轴进行，不产生绕视线的自转，因此过程中不会越拖越歪（无 roll 漂移）。
 *
 * @par 缩放锚点
 *   `Zoom` 的锚点是光标在焦平面（过目标点、垂直于视线的平面）上的落点。缩放前
 *   相机沿视线方向绕该点等比缩放，于是该像素对应的三维点保持在原屏幕位置。
 */
#ifndef BPX_GLVIEWER_ORBITCAMERA_H_INCLUDED
#define BPX_GLVIEWER_ORBITCAMERA_H_INCLUDED

#include "BpxMat4.h"

#include "BpxNs.h"

namespace BpxNsVisual
{

/// 轨道相机（正交标架 + 距离 + 取景半径）
class BpxOrbitCamera
{
public:
    /// 初始视角等价于 yaw = -35°、pitch = 22°
    BpxOrbitCamera() noexcept;

    /// 按包围球取景：只改目标点与距离，保留当前视角
    void Fit(const BpxVec3f& center, float radius, float fieldOfViewDeg, float fitMargin) noexcept;

    /// 鼠标拖动旋转：以像素位移为输入，绕屏幕轴旋转
    void Orbit(float deltaX, float deltaY) noexcept;

    /**
     * @brief 屏幕平移：以像素位移为输入，把注视点沿屏幕右/上方向移动
     * @param viewportHeight 视口高度（像素），用来把像素位移换算成世界长度
     * @note  一像素对应的世界长度取焦平面上的尺度 2·D·tan(fov/2)/H，
     *        因此远近不同时拖动同样"跟手"，不会近处飞快远处拖不动
     */
    void Pan(float deltaX, float deltaY, float viewportHeight) noexcept;

    /// 光标锚定缩放：`ndc` 是 [-1,1] 的设备坐标（y 向上），`aspect` 为宽高比
    void Zoom(float factor, float ndcX, float ndcY, float aspect) noexcept;

    /// 以视口中心为锚点的缩放，等价于 `Zoom(factor, 0, 0, 1)`
    void Zoom(float factor) noexcept;

    // ---------------------------------------------------------------- 查询
    BpxVec3f Eye() const noexcept;             ///< 相机位置
    const BpxVec3f& Target() const noexcept;   ///< 注视点（焦平面过这一点）
    BpxVec3f Forward() const noexcept;         ///< 视线方向（eye → target），单位向量
    BpxVec3f Right() const noexcept;           ///< 屏幕右方向，单位向量
    BpxVec3f Up() const noexcept;              ///< 屏幕上方向，单位向量

    float Distance() const noexcept;           ///< 相机到注视点的距离
    float NearPlane() const noexcept;          ///< 近裁剪面，随距离与场景半径变化
    float FarPlane() const noexcept;           ///< 远裁剪面

private:
    /// 把标架绕单位轴旋转 `radians`（右手正方向）
    void RotateFrame(const BpxVec3f& axis, float radians) noexcept;

    float MinDistance() const noexcept;
    float MaxDistance() const noexcept;

    BpxVec3f m_Target = BpxVec3f(0.0f, 0.0f, 0.0f);
    float m_Distance = 10.0f;
    float m_Radius = 1.0f;
    float m_FieldOfViewDeg = 45.0f;

    // 视角以一个正交标架表示：Forward 与 Up 始终互相垂直，Right = Forward × Up，
    // 因此没有"偏航角/俯仰角"这种会在背面失效的表示
    BpxVec3f m_Forward = BpxVec3f(0.0f, 0.0f, -1.0f);
    BpxVec3f m_Up = BpxVec3f(0.0f, 1.0f, 0.0f);
};

}  // namespace BpxNsVisual
#endif  // BPX_GLVIEWER_ORBITCAMERA_H_INCLUDED
