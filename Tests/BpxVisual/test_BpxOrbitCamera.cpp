/**
 * @file    test_BpxOrbitCamera.cpp
 * @brief   轨道相机：屏幕轴旋转、光标锚定缩放与取景
 * @ingroup Tests
 */
#include <gtest/gtest.h>

#include "BpxMat4.h"
#include "BpxNs.h"
#include "BpxOrbitCamera.h"

#include <cmath>

using namespace BpxNsVisual;

namespace
{
constexpr float kDegToRad = 3.14159265358979323846f / 180.0f;
constexpr float kFieldOfViewDeg = 45.0f;
constexpr float kFitMargin = 1.35f;
constexpr float kTolerance = 1e-4f;

/// 相机基是否构成右手正交标架（翻转、倒置后也必须成立）
void ExpectOrthonormalFrame(const BpxOrbitCamera& camera)
{
    const BpxVec3f forward = camera.Forward();
    const BpxVec3f right = camera.Right();
    const BpxVec3f up = camera.Up();

    EXPECT_NEAR(BpxDot(forward, forward), 1.0f, kTolerance);
    EXPECT_NEAR(BpxDot(right, right), 1.0f, kTolerance);
    EXPECT_NEAR(BpxDot(up, up), 1.0f, kTolerance);

    EXPECT_NEAR(BpxDot(forward, right), 0.0f, kTolerance);
    EXPECT_NEAR(BpxDot(forward, up), 0.0f, kTolerance);
    EXPECT_NEAR(BpxDot(right, up), 0.0f, kTolerance);

    // Right = Forward × Up，右手系
    const BpxVec3f cross = BpxCross(forward, up);
    EXPECT_NEAR(cross.X, right.X, kTolerance);
    EXPECT_NEAR(cross.Y, right.Y, kTolerance);
    EXPECT_NEAR(cross.Z, right.Z, kTolerance);
}

/// 水平拖动后视线沿屏幕右方向的位移量（正值表示"模型跟手"）
float HorizontalDragAlongRight(const BpxOrbitCamera& before, const BpxOrbitCamera& after)
{
    const BpxVec3f deltaForward = after.Forward() - before.Forward();
    return BpxDot(deltaForward, before.Right());
}

/// 光标射线落在焦平面上的点：缩放锚点
BpxVec3f ComputeAnchor(const BpxOrbitCamera& camera, float ndcX, float ndcY, float aspect)
{
    const float halfTan = std::tan(kFieldOfViewDeg * 0.5f * kDegToRad);
    const BpxVec3f direction = BpxNormalize(camera.Forward() +
                                            camera.Right() * (ndcX * halfTan * aspect) +
                                            camera.Up() * (ndcY * halfTan));
    const float along = BpxDot(direction, camera.Forward());
    return camera.Eye() + direction * (camera.Distance() / along);
}

/// 把世界点投到设备坐标，用来验证锚点在屏幕上没有移动
void ProjectToNdc(const BpxOrbitCamera& camera, const BpxVec3f& point, float aspect,
                  float& ndcX, float& ndcY)
{
    const float halfTan = std::tan(kFieldOfViewDeg * 0.5f * kDegToRad);
    const BpxVec3f relative = point - camera.Eye();
    const float depth = BpxDot(relative, camera.Forward());

    ndcX = BpxDot(relative, camera.Right()) / (depth * halfTan * aspect);
    ndcY = BpxDot(relative, camera.Up()) / (depth * halfTan);
}
}  // namespace

// VC-01 Fit：距离由半径、视场与留白系数决定，裁剪面随距离移动
TEST(OrbitCamera, Fit_PlacesCameraAtFieldOfViewDistance)
{
    BpxOrbitCamera camera;
    camera.Fit(BpxVec3f(1.0f, 2.0f, 3.0f), 5.0f, kFieldOfViewDeg, kFitMargin);

    const float halfTan = std::tan(kFieldOfViewDeg * 0.5f * kDegToRad);
    EXPECT_NEAR(camera.Distance(), 5.0f / halfTan * kFitMargin, 1e-3f);
    EXPECT_NEAR(camera.Target().X, 1.0f, kTolerance);
    EXPECT_NEAR(camera.Target().Y, 2.0f, kTolerance);
    EXPECT_NEAR(camera.Target().Z, 3.0f, kTolerance);

    EXPECT_LT(camera.NearPlane(), camera.Distance());
    EXPECT_GT(camera.FarPlane(), camera.Distance());
    ExpectOrthonormalFrame(camera);
}

// VC-02 任意大幅拖动后标架仍正交归一（没有万向锁、没有漂移）
TEST(OrbitCamera, Orbit_LargeDragsKeepFrameOrthonormal)
{
    BpxOrbitCamera camera;
    camera.Fit(BpxVec3f(0.0f, 0.0f, 0.0f), 1.0f, kFieldOfViewDeg, kFitMargin);

    for (int i = 0; i < 40; ++i)
    {
        camera.Orbit(1200.0f, 4000.0f);
        ExpectOrthonormalFrame(camera);
    }
}

// VC-03 竖直拖动 180° 后相机翻到背面：屏幕上方向朝下，视线朝上
TEST(OrbitCamera, Orbit_HalfTurn_PutsCameraBehindModel)
{
    BpxOrbitCamera camera;
    camera.Fit(BpxVec3f(0.0f, 0.0f, 0.0f), 1.0f, kFieldOfViewDeg, kFitMargin);

    EXPECT_GT(camera.Eye().Y, 0.0f);      // 初始视角相机在上方
    EXPECT_GT(camera.Up().Y, 0.0f);

    // 0.32°/px，562.5px 正好 180°
    camera.Orbit(0.0f, 562.5f);

    EXPECT_LT(camera.Eye().Y, 0.0f);      // 相机沉到目标点下方
    EXPECT_GT(camera.Forward().Y, 0.0f);  // 视线朝上，画面上下颠倒
    EXPECT_LT(camera.Up().Y, 0.0f);       // 屏幕上方向翻到世界下方
    ExpectOrthonormalFrame(camera);
}

// VC-04 翻到背面后，水平拖动方向与正面一致：视线始终往屏幕右侧走
TEST(OrbitCamera, Orbit_HorizontalSenseIsScreenRelativeOnBothSides)
{
    BpxOrbitCamera upright;
    upright.Fit(BpxVec3f(0.0f, 0.0f, 0.0f), 1.0f, kFieldOfViewDeg, kFitMargin);

    const BpxOrbitCamera uprightBefore = upright;
    BpxOrbitCamera uprightAfter = upright;
    uprightAfter.Orbit(10.0f, 0.0f);
    EXPECT_GT(HorizontalDragAlongRight(uprightBefore, uprightAfter), 0.0f);

    // 转到背面（竖直拖动 180°）
    BpxOrbitCamera behind;
    behind.Fit(BpxVec3f(0.0f, 0.0f, 0.0f), 1.0f, kFieldOfViewDeg, kFitMargin);
    behind.Orbit(0.0f, 562.5f);

    // 同样向右拖动：屏幕位移方向必须与正面一致，而不是反过来
    const BpxOrbitCamera behindBefore = behind;
    BpxOrbitCamera behindAfter = behind;
    behindAfter.Orbit(10.0f, 0.0f);
    EXPECT_GT(HorizontalDragAlongRight(behindBefore, behindAfter), 0.0f);

    // 水平拖动只绕屏幕上方向转，屏幕上方向本身不变，不会引入自转
    EXPECT_NEAR(behindAfter.Up().X, behindBefore.Up().X, kTolerance);
    EXPECT_NEAR(behindAfter.Up().Y, behindBefore.Up().Y, kTolerance);
    EXPECT_NEAR(behindAfter.Up().Z, behindBefore.Up().Z, kTolerance);
}

// VC-05 光标锚定缩放：锚点在屏幕上坐标不变，距离按比例变化
TEST(OrbitCamera, Zoom_KeepsCursorAnchorFixedOnScreen)
{
    BpxOrbitCamera camera;
    camera.Fit(BpxVec3f(0.5f, -1.0f, 2.0f), 4.0f, kFieldOfViewDeg, kFitMargin);

    const float aspect = 1.6f;
    const float ndcX = 0.45f;
    const float ndcY = 0.30f;

    const BpxVec3f anchor = ComputeAnchor(camera, ndcX, ndcY, aspect);
    const float distanceBefore = camera.Distance();
    const BpxVec3f targetBefore = camera.Target();

    camera.Zoom(0.5f, ndcX, ndcY, aspect);

    EXPECT_NEAR(camera.Distance(), distanceBefore * 0.5f, 1e-3f);

    float projectedX = 0.0f;
    float projectedY = 0.0f;
    ProjectToNdc(camera, anchor, aspect, projectedX, projectedY);

    EXPECT_NEAR(projectedX, ndcX, 1e-4f);
    EXPECT_NEAR(projectedY, ndcY, 1e-4f);

    // 锚点不在视中心，因此注视点必须平移才能保持画面
    EXPECT_GT(std::fabs(camera.Target().X - targetBefore.X) +
              std::fabs(camera.Target().Y - targetBefore.Y) +
              std::fabs(camera.Target().Z - targetBefore.Z), 1e-4f);
    ExpectOrthonormalFrame(camera);
}

// VC-06 居中缩放：锚点在视中心时只改距离，注视点不动
TEST(OrbitCamera, ZoomAtCenter_KeepsTarget)
{
    BpxOrbitCamera camera;
    camera.Fit(BpxVec3f(3.0f, 0.0f, -2.0f), 2.0f, kFieldOfViewDeg, kFitMargin);

    const float distanceBefore = camera.Distance();
    const BpxVec3f targetBefore = camera.Target();

    camera.Zoom(2.0f);

    EXPECT_NEAR(camera.Distance(), distanceBefore * 2.0f, 1e-3f);
    EXPECT_NEAR(camera.Target().X, targetBefore.X, kTolerance);
    EXPECT_NEAR(camera.Target().Y, targetBefore.Y, kTolerance);
    EXPECT_NEAR(camera.Target().Z, targetBefore.Z, kTolerance);
}

// VC-07 距离夹紧：极小/极大比例都落在场景半径的 [5%, 200%]
TEST(OrbitCamera, Zoom_ClampsDistanceToSceneRadius)
{
    BpxOrbitCamera camera;
    camera.Fit(BpxVec3f(0.0f, 0.0f, 0.0f), 2.0f, kFieldOfViewDeg, kFitMargin);

    camera.Zoom(1e-6f);
    EXPECT_NEAR(camera.Distance(), 2.0f * 0.05f, 1e-4f);

    camera.Zoom(1e6f);
    EXPECT_NEAR(camera.Distance(), 2.0f * 200.0f, 1e-2f);
}

// VC-08 非正比例不改状态
TEST(OrbitCamera, Zoom_IgnoresNonPositiveFactor)
{
    BpxOrbitCamera camera;
    camera.Fit(BpxVec3f(0.0f, 0.0f, 0.0f), 1.0f, kFieldOfViewDeg, kFitMargin);

    const float distanceBefore = camera.Distance();

    camera.Zoom(0.0f);
    camera.Zoom(-2.0f);

    EXPECT_NEAR(camera.Distance(), distanceBefore, 1e-5f);
}

// VC-09 中键平移：一像素对应的世界长度 = 2·D·tan(fov/2)/H，方向与拖动相反
TEST(OrbitCamera, Pan_MovesTargetOppositeToDrag)
{
    BpxOrbitCamera camera;
    camera.Fit(BpxVec3f(0.0f, 0.0f, 0.0f), 2.0f, kFieldOfViewDeg, kFitMargin);

    const float viewportHeight = 600.0f;
    const float halfTan = std::tan(kFieldOfViewDeg * 0.5f * kDegToRad);
    const float worldPerPixel = 2.0f * camera.Distance() * halfTan / viewportHeight;

    const BpxVec3f targetBefore = camera.Target();
    const BpxVec3f right = camera.Right();
    const BpxVec3f up = camera.Up();

    camera.Pan(30.0f, 0.0f, viewportHeight);

    const BpxVec3f delta = camera.Target() - targetBefore;

    // 向右拖：注视点往 -Right 走，画面上模型右移
    EXPECT_NEAR(BpxDot(delta, right), -30.0f * worldPerPixel, 1e-3f);
    EXPECT_NEAR(BpxDot(delta, up), 0.0f, 1e-4f);

    // 平移不改变距离与视角
    EXPECT_NEAR(camera.Distance(), 2.0f / halfTan * kFitMargin, 1e-3f);
    ExpectOrthonormalFrame(camera);
}

// VC-10 竖直平移方向正确；视口高度非法时不做任何事
TEST(OrbitCamera, Pan_VerticalDirectionAndInvalidViewport)
{
    BpxOrbitCamera camera;
    camera.Fit(BpxVec3f(0.0f, 0.0f, 0.0f), 1.0f, kFieldOfViewDeg, kFitMargin);

    const BpxVec3f targetBefore = camera.Target();
    const BpxVec3f up = camera.Up();

    // 向上拖（dy < 0）：注视点往 -Up 走，画面上模型上移
    camera.Pan(0.0f, -40.0f, 500.0f);
    EXPECT_LT(BpxDot(camera.Target() - targetBefore, up), 0.0f);

    const BpxVec3f targetAfter = camera.Target();

    camera.Pan(100.0f, 100.0f, 0.0f);
    EXPECT_NEAR(camera.Target().X, targetAfter.X, 1e-5f);
    EXPECT_NEAR(camera.Target().Y, targetAfter.Y, 1e-5f);
    EXPECT_NEAR(camera.Target().Z, targetAfter.Z, 1e-5f);
}
