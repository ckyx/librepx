# BpxMat4 极简矩阵与向量

- 头文件 `src/BpxVisual/BpxMat4.h`
- 所属库 `bpx_visual`（产物 `bpx.visual.lib` / `bpx.visual.dll`）
- 模块 可视化 · 数学
- 测试 由 `Tests/test_BpxViewer.cpp` 间接覆盖（矩阵正确性靠画面与相机行为保证）

## 职责

只做查看器需要的四件事：单位矩阵、矩阵相乘、透视投影、观察矩阵。全部为
**内联实现、不产生导出符号**，也不需要引入任何数学库依赖。

## 存储约定

列主序：`M[列 * 4 + 行]`。因此 `M[0..3]` 是第一列，`M[12..14]` 是平移分量所在的
第四列。这样的布局可以直接传给 `glUniformMatrix4fv` 并把 `transpose` 设为
`GL_FALSE`，CPU 端不需要再做一次转置。

这一点是最容易出错的地方：从行主序资料抄公式时，必须重新摆放下标。

## BpxVec3f

| 成员 / 函数 | 说明 |
| --- | --- |
| `X` `Y` `Z` | `float`，默认 0 |
| `BpxVec3f()` | 默认构造，零向量 |
| `BpxVec3f(float x, float y, float z)` | 三分量构造 |
| `operator+` `operator-` | 分量相加减 |
| `operator*(BpxVec3f, float)` | 标量乘 |
| `BpxDot(a, b)` | 点积 |
| `BpxCross(a, b)` | 叉积 |
| `BpxNormalize(v)` | 单位化，**零向量返回零向量** |

`BpxNormalize` 对零向量不抛异常也不返回 NaN，而是原样返回。这是一个刻意的选择：
相机参数退化（`eye == target` 或 `up` 与视线平行）时不会崩，画面表现是相机失效，
便于定位而不是抛出难追的异常。调用方仍需自己保证参数不退化。

## BpxMat4

| 成员 | 说明 |
| --- | --- |
| `float M[16]` | 列主序矩阵数据，默认单位矩阵 |
| `static BpxMat4 Identity()` | 单位矩阵 |
| `BpxMat4 operator*(const BpxMat4& rhs) const` | 右乘，返回 `this * rhs` |

`operator*` 的语义是右乘：`result = A * B` 表示先应用 B 再应用 A。构造 MVP 时
写 `projection * view`，不要反过来。

## 自由函数

### BpxPerspective

```cpp
BpxMat4 BpxPerspective(float fovYRadians, float aspect, float nearPlane, float farPlane);
```

| 参数 | 约束 |
| --- | --- |
| `fovYRadians` | 垂直视场角，**弧度**不是角度 |
| `aspect` | 窗口宽除以高 |
| `nearPlane` | 必须为正 |
| `farPlane` | 必须大于 `nearPlane` |

视角换算：`BpxViewerOptions::FieldOfView` 以度为单位，进这里前必须乘
\(\pi/180\)。

### BpxLookAt

```cpp
BpxMat4 BpxLookAt(const BpxVec3f& eye, const BpxVec3f& target, const BpxVec3f& up);
```

右手系，与 `gluLookAt` 等价：

1. `forward = normalize(target - eye)`
2. `right = normalize(cross(forward, up))`
3. `upward = cross(right, forward)`
4. 前三列放基向量，第四列放平移 `-dot(right, eye)`、`-dot(upward, eye)`、`dot(forward, eye)`

`up` 与视线平行时 `cross` 退化，`right` 变成零向量，观察矩阵失去意义。
调用方必须避免这种情况。

## 用法

```cpp
#include "BpxMat4.h"

const float fovRadians = 45.0f * 3.14159265f / 180.0f;

const BpxMat4 projection = BpxPerspective(fovRadians,
                                          1600.0f / 900.0f,
                                          0.1f,
                                          10000.0f);

const BpxVec3f eye(500.0f, -600.0f, 400.0f);
const BpxVec3f target(0.0f, 0.0f, 0.0f);
const BpxVec3f up(0.0f, 0.0f, 1.0f);

const BpxMat4 view = BpxLookAt(eye, target, up);
const BpxMat4 mvp  = projection * view;      // 先 view 后 projection

program.SetMatrix4("uMvp", mvp);
```

本例 `up` 取 +Z，因为库内几何以 Z 为竖向（mm 制、板类零件位于 XY 平面）。
若沿用 GL 习惯取 +Y 作 up，俯视时会出现相机翻转。

## 单位与精度

- 全部 `float`，与 GL 顶点格式一致，不做 `double` 中转。
- 库内几何单位为毫米，`nearPlane` 与 `farPlane` 也按毫米给。取 `0.1f / 10000.0f`
  覆盖十米量级的板件同时保留近处细节。
- 模型坐标量级到 1e6 mm 时，`float` 有效位约 7 位十进制，会出现可见抖动。
  这属于上游数据精度问题，不是矩阵实现的问题。

## 相关类型

- `BpxViewer`：MVP 的实际构造者
- `BpxVisualShape`：包围盒中心与半径用于算 `eye`
- `BpxPerspective` `BpxLookAt`：两个自由函数
