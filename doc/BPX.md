# librepx 详细说明（BPX）

本文件是 librepx 的完整说明：三个产物与依赖方向、模块树与命名空间、命名契约、
所有权模型、建模器与几何契约、可视化、构建与关键选项、作为依赖使用、目录结构与
测试基线。根目录 [README](../README.md) 只做导览。

文档目录与 `src` 的模块结构镜像：

```
doc/
├── BPX.md                    本文件（总体说明）
├── Bpx/                      核心库 bpx
│   ├── Foundation/           BpxHandle、BpxTolerance
│   ├── Geometry/             点/向量、曲线、平面与高级曲面
│   ├── Topology/             Vertex / Edge / CoEdge / Wire / Solid / Compound
│   ├── Shape/                BpxTpStorage、BpxTpIndex
│   ├── Mesh/                 BpxMesh
├── BpxIo/                    版本入口、Step/BpxSTEPMapping
└── BpxVisual/                GL 封装、VShape/VProperty、OrbitCamera、Viewer
```

## 三个产物

| 库 | 目标名 | 别名 | 内涵 | 依赖 |
| --- | --- | --- | --- | --- |
| `bpx.lib` / `bpx.dll` | `bpx` | `librepx::bpx` | 核心：几何、拓扑、句柄、建模器、网格、算法 | 无 |
| `bpx.io.lib` / `bpx.io.dll` | `bpx_io` | `librepx::bpx_io` | 文件交换：BPX / STEP / STL | `bpx` |
| `bpx.visual.lib` / `bpx.visual.dll` | `bpx_visual` | `librepx::bpx_visual` | 现代 OpenGL 可视化（线框 + 实心面） | `bpx`、GLFW、系统 OpenGL |

依赖方向单向向下：`bpx.visual` 与 `bpx.io` 都使用 `bpx` 的类型，`bpx` 不知道它们存在。
`librepx::librepx` 是伞形目标，聚合 `bpx` 与 `bpx.io`，不含实体产物。

## 模块树与依赖方向

```
src/Bpx/                                      命名空间
├── Foundation/    BpxCore、BpxRefCounted、BpxHandle、BpxResult、BpxNs   BpxNsFoundation
├── Math/          BpxPoint2d、BpxPolygon2d、BpxMath（标量/向量工具）    BpxNsMath
├── Geometry/      BpxPoint3d、BpxVector3d、曲线、曲面（平面 + 高级曲面）BpxNsGeometry
├── Topology/      BpxTpShape / BpxTpVertex / … / BpxTpCompound          BpxNsTopology
├── Shape/         BpxShape + 八个类型化句柄、BpxTpGraph / BpxTpStorage / BpxTpIndex  BpxNsShape
├── Mesh/          BpxIncrementalMesh、各网格器、BpxBandGridMesher       BpxNsMesh
└── Algorithms/    求交、圆角、离散化、检查（*Algo 后缀）                 BpxNsAlgorithms
src/BpxIo/      BPX / STEP / STL 读写                                  BpxNsIo
src/BpxVisual/  BpxViewer、BpxVShape、GL 封装                       BpxNsVisual
```

一个模块一个命名空间，名字固定为 `BpxNs` + 模块名（见 `src/Bpx/Foundation/BpxNs.h`
与 [Bpx/Foundation/BpxNs.md](Bpx/Foundation/BpxNs.md)）。**所有命名空间都是扁平顶层，不嵌套**：模块内部的
实现细节另占顶层 `BpxNsMeshDetail`，不存在 `BpxNsMesh::detail` 这种两级名字。
模块内部互相引用不必写前缀，库外调用方写全限定名：
`BpxNsMesh::BpxBandGridMesher`、`BpxNsGeometry::BpxPoint3d`。

依赖方向：`Foundation → Geometry → Topology → Shape → Modeling`。`Mesh` 依赖
`Topology`/`Geometry`；`BpxVisual` 与 `BpxIo` 是 `src/` 下与 `Bpx` 并列的兄弟库，
只依赖 `bpx`，不会被 `bpx` 反向依赖。`Bpx` 下的子目录只做源码分组，全部编进同一个
`bpx` 目标，不产生中间库。

## 命名契约

| 层 | 名字 | 说明 |
| --- | --- | --- |
| 通用形状句柄 | `BpxShape` | OCC 风格的通用形状引用：图句柄 + 根实体指针，可装任意类型 |
| 类型化句柄 | `BpxVertex` / `BpxEdge` / `BpxCoEdge` / `BpxWire` / `BpxFace` / `BpxShell` / `BpxSolid` / `BpxCompound` | 薄包装，构造时校验 `ShapeType`，`Data()` / `operator->` 拿到对应数据实体 |
| 数据实体 | `BpxTpShape` / `BpxTpVertex` / `BpxTpEdge` / `BpxTpCoEdge` / `BpxTpWire` / `BpxTpFace` / `BpxTpShell` / `BpxTpSolid` / `BpxTpCompound` | `BpxRefCounted` 派生，真正持有几何/拓扑关系；`Tp` 表示 topology |
| 内部容器 | `BpxTpGraph` / `BpxTpStorage` / `BpxTpIndex` | 图的持有者、实体表与邻接索引；构造器/IO/可视化使用，不是公开建模入口 |
| 曲线/曲面 | `BpxCurve3d`、`BpxSurface3d` + 具体实现 | 几何对象本身也由 `BpxHandle` 管理 |

没有额外的“零件/形状表示”包装层：`BpxVertex` 是句柄，数据实体是
`BpxTpVertex`。方法、成员与变量不带 `Bpx` 前缀（`CreateVertex`、`FindEdge`、
`m_NextVertexId`）。命名空间只按模块分，不按类分：`BpxNsTopology::BpxTpFace`。

其余命名约定：

- **类名 = 文件名**，一个类一份头文件；头文件只声明，实现放 `.cpp`。
- **算法模块**的类型统一 `*Algo` 后缀（`BpxIntersectAlgo`、`BpxShapeCheckAlgo`、
  `BpxProfilePlaneAlgo`），且一律是 `class`，不用裸结构体。
- **纯数据聚合**（返回结果、轻量描述）用 `struct`，例如 `BpxFFIntersectResult`、
  `BpxIntersectPolyline`。
- **可视化类**统一 `Bpx` 前缀、不带 `V` 冗余（`BpxOrbitCamera`、`BpxVShape`、
  `BpxVProperty`、`BpxViewer`）。

## 所有权模型

- **`BpxHandle<T>` 是核心中唯一的智能指针**：侵入式原子引用计数，拷贝 +1、移动转移、
  最后一个句柄释放时对象自销毁。`BpxMakeHandle<T>(...)` 在堆上构造并返回计数 1 的句柄。
- **借用引用**用 `BpxHandle<T>(ptr, BpxBorrowTag::Borrow)`：只登记指针，不增减计数，
  调用方必须保证对象活得更久。拓扑/曲面族的 `const T&` 重载都走借用路径。
- **图令牌身份**：每个 `BpxTpShape` 携带 `BpxGraphToken`，`BpxTpStorage` 构造时从进程级
  原子计数器领取唯一令牌。`BpxTpShape::IsSame` 要求类型、非零 Id **和** 令牌都相同，
  因此两个图里各自编号为 1 的实体不会被误判为同一实体；跨图组合仍可通过句柄保活。
- **形状生命周期独立于 Maker**：Maker 只持有 `BpxHandle<BpxShape> m_Shape`，
  `Shape()` 返回句柄副本，Maker 析构后形状仍然有效；子实体由父实体的拥有句柄链保活，
  不依赖某个中央仓储是否还活着。

## 建模器

`src/Bpx/Modeling` 只有这几个类：基类 `BpxMakeShape`、原语 `BpxMakePrimary`、拉伸 `BpxMakeExtrusion`、旋转 `BpxMakeRevolution`、三原语 `BpxMakeCube`/`BpxMakeCylinder`/`BpxMakeSphere`、复合 `BpxMakeCompound`、圆角 `BpxMakeFillet`、倒角 `BpxMakeChamfer`。

| 类 | 产物 | 构造参数 |
| --- | --- | --- |
| `BpxMakeExtrusion` | `BpxResult<BpxSolid>` | (profile, direction, height)、(profile, displacement) |
| `BpxMakeCube` | `BpxResult<BpxSolid>` | (size)、(corner, size)、(corner, sx, sy, sz) |
| `BpxMakeCylinder` | `BpxResult<BpxSolid>` | (radius, height)、(baseCenter, radius, height) |
| `BpxMakeRevolution` | `BpxResult<BpxSolid>` | (profile, axisOrigin, axisDirection[, angle = 2π]) |
| `BpxMakeSphere` | `BpxResult<BpxSolid>` | (radius)、(center, radius)；解析球面（单张旋转面） |
| `BpxMakeCompound` | `BpxResult<BpxCompound>` | (shapes)（允许跨图，拥有句柄） |
| `BpxMakeFillet` | `BpxResult<BpxCompound>` | (shape, edge, radius, tolerance) |
| `BpxMakeChamfer` | `BpxResult<BpxCompound>` | (shape, edge, distance, tolerance) |
| `BpxMakePrimary` | `BpxResult<BpxVertex/Edge/Wire/Face/Compound>` | 点、两点、点列、曲线、线框(+平面)、形状列表 |

`BpxMakeShape` 提供 `Shape()`（`BpxShape` 副本）与泛型 `Make()`（`BpxResult<BpxShape>`），
派生类各自内联类型化 `Make()`。

装配输入不必手搓仓储：`BpxMakePrimary` 把「点 → 线框 → 面 → 复合体」收进一个自带图的对象，
同一实例内按坐标与端点自动复用点、直线边。圆角/倒角的输入（形状 + 共享棱）通常直接由它拼出来。

中间的顶点/边/线框/面/壳/体不再各写一个 Maker：直接用 `BpxTpStorage::CreateVertex` /
`CreateEdge` / `CreateCoEdge` / `CreateWire` / `CreateFace` / `CreateShell` / `CreateSolid`
现场装配，外层包 `BpxShape`。测试里需要一步到位的点列装配时用 `Tests/Support/Support.h` 的同名夹具。
详见 [BpxMakeShape](Bpx/Modeling/BpxMakeShape.md)。

## 几何

`BpxSurface3d` 的当前契约：

```cpp
virtual BpxPoint3d Value(double u, double v) const = 0;
virtual BpxVector3d Normal(double u, double v) const = 0;          // 单位长度
virtual BpxHandle<BpxSurface3d> Clone() const = 0;
virtual void ParameterDomain(double& uMin, double& uMax,
                             double& vMin, double& vMax) const;    // 默认 [0,1]²
```

具体实现：`BpxPlaneSurface`，以及高级曲面 `BpxBezierSurface`、`BpxNurbsSurface`、
`BpxCylinderSurface`、`BpxSphereSurface`、`BpxTorusSurface`、`BpxRevolutionSurface`。
`ParameterDomain` 给出各自的名义参数域（如圆柱 `[0,2π]×[0,1]`、球面 `[0,2π]×[0,π]`），
供可视化等上层做参数采样。详见 [Bpx/Geometry/BpxSurface3d.md](Bpx/Geometry/BpxSurface3d.md)
与 [Bpx/Geometry/BpxAdvancedSurfaces.md](Bpx/Geometry/BpxAdvancedSurfaces.md)。

## 可视化

`BpxVShape(BpxShape shape, int segmentsPerEdge = 16, double linearDeflection = 0.1)`
一次性烘好折线、端点与三角网格。三角化全部交给 Mesh 层（`BpxIncrementalMesh` 按面类型
选择网格器：平面方格、曲面参数域、带孔裁剪），再把 `BpxMesh` 经 `BpxMeshToGl` 转成
`BpxGlMesh`；面的显示线框直接取三角网格的边界边，与着色面严丝合缝。详见
[BpxVisual/BpxVShape.md](BpxVisual/BpxVShape.md) 与 [Bpx/Mesh/BpxMesh.md](Bpx/Mesh/BpxMesh.md)。

外观由 `BpxVProperty` 承载（线宽、线色、面/边/顶点/网格线显隐），`BpxViewer` 按属性分流
绘制。交互为左键旋转、中键平移、右键缩放（见 [BpxVisual/BpxViewer.md](BpxVisual/BpxViewer.md)、
[BpxVisual/BpxOrbitCamera.md](BpxVisual/BpxOrbitCamera.md)）。

端到端上屏示例是 `src/BpxTools/view_Tool.cpp` 编译出的 `view_Tool`：读取 STEP / BPX 后开窗
显示，`--headless` 时只打印三角形数，属于人工运行的工具程序，不注册为 CTest 用例。
窗口类用例需要真实 GL 上下文，设置 `LIBREPX_RUN_WINDOW_TESTS=1` 后才会真正创建。

## 文档索引

### 公共基础 `src/Bpx/Foundation`

| 类型 | 内容 |
| --- | --- |
| [BpxHandle](Bpx/Foundation/BpxHandle.md) | 侵入式引用计数句柄、借用标签、图令牌与所有权约定 |
| [BpxTolerance](Bpx/Foundation/BpxTolerance.md) | 全局容差常量与尺度约定 |

### 几何 `src/Bpx/Geometry`

| 类型 | 内容 |
| --- | --- |
| [BpxPoint3d](Bpx/Geometry/BpxPoint3d.md) | 三维点，距离与 1e6 mm 量级数值边界 |
| [BpxVector3d](Bpx/Geometry/BpxVector3d.md) | 三维向量，模长、归一化与叉积 |
| [BpxCurve2d](Bpx/Geometry/BpxCurve2d.md) | 平面参数曲线 |
| [BpxCurve3d](Bpx/Geometry/BpxCurve3d.md) | 参数曲线抽象基类（`Value` / `Clone`） |
| [BpxLine3d](Bpx/Geometry/BpxLine3d.md) | 无限直线 `P(t)=O+t·D` |
| [BpxBezier3d](Bpx/Geometry/BpxBezier3d.md) | 任意次 Bézier 曲线，de Casteljau 求值 |
| [BpxSurface3d](Bpx/Geometry/BpxSurface3d.md) | 参数曲面基类：Value / Normal / Clone / ParameterDomain |
| [BpxPlaneSurface](Bpx/Geometry/BpxPlaneSurface.md) | 参数平面，法向恒定 |
| [BpxLinearSweepSurface](Bpx/Geometry/BpxLinearSweepSurface.md) | 线性扫掠曲面 |
| [BpxRotatedCurve3d](Bpx/Geometry/BpxRotatedCurve3d.md) | 绕轴旋转的曲线包装（旋转体终止角轮廓） |
| [高级曲面](Bpx/Geometry/BpxAdvancedSurfaces.md) | Bézier / NURBS / 圆柱 / 球 / 圆环 / 旋转曲面 |

### 拓扑 `src/Bpx/Topology`

| 类型 | 内容 |
| --- | --- |
| [BpxVertex](Bpx/Topology/BpxVertex.md) | 类型化顶点句柄与 `BpxTpVertex` 数据实体 |
| [BpxEdge](Bpx/Topology/BpxEdge.md) | 类型化边句柄、参数区间与端点一致性 |
| [BpxCoEdge](Bpx/Topology/BpxCoEdge.md) | 边在一次使用中的身份，方向叠加 |
| [BpxWire](Bpx/Topology/BpxWire.md) | 有序 CoEdge 链，连通/闭合判定 |
| [BpxSolid](Bpx/Topology/BpxSolid.md) | 体外壳/内壳句柄、封闭流形校验 |
| [BpxCompound](Bpx/Topology/BpxCompound.md) | 复合体，拥有句柄、允许跨图 |

### 形状 `src/Bpx/Shape`

| 类型 | 内容 |
| --- | --- |
| [BpxTpStorage](Bpx/Shape/BpxTpStorage.md) | 内部实体表、图令牌与创建接口 |
| [BpxTpIndex](Bpx/Shape/BpxTpIndex.md) | 内部邻接索引与封闭流形判定 |

### 建模 `src/Bpx/Modeling`

| 类型 | 内容 |
| --- | --- |
| [BpxMakeShape](Bpx/Modeling/BpxMakeShape.md) | 基类、`BpxMakeExtrusion`、`BpxMakeCompound` |
| [BpxMakeExtrusion](Bpx/Modeling/BpxMakeExtrusion.md) | 拉伸建模器 |
| [BpxMakeCube](Bpx/Modeling/BpxMakeCube.md) | 长方体/立方体建模器（底面四边形拉伸） |
| [BpxMakeCylinder](Bpx/Modeling/BpxMakeCylinder.md) | 圆柱建模器（圆轮廓拉伸，轴线 +Z） |
| [BpxMakeRevolution](Bpx/Modeling/BpxMakeRevolution.md) | 旋转建模器（整周无端盖 / 局部角两端盖） |
| [BpxMakeSphere](Bpx/Modeling/BpxMakeSphere.md) | 球体建模器（解析球面，单张旋转面） |
| [BpxMakeFillet](Bpx/Modeling/BpxMakeFillet.md) | 圆角建模器（平面凸棱 + 圆柱过渡面） |
| [BpxMakeChamfer](Bpx/Modeling/BpxMakeChamfer.md) | 倒角建模器（平面凸棱 + 平面过渡面） |
| [BpxMakePrimary](Bpx/Modeling/BpxMakePrimary.md) | 原语构造器：点、边、线框、面、复合体（MakeAs 取类型） |

### 网格 `src/Bpx/Mesh`

| 类型 | 内容 |
| --- | --- |
| [BpxMesh](Bpx/Mesh/BpxMesh.md) | 面/壳/实体三角化成三角汤（平面裁剪 + 曲面参数采样） |

### 算法 `src/Bpx/Algorithms`

| 类型 | 内容 |
| --- | --- |
| [BpxShapeCheckAlgo](Bpx/Algorithms/BpxShapeCheckAlgo.md) | 形状有效性检查 |
| [BpxProfilePlane](Bpx/Algorithms/BpxProfilePlane.md) | 平面轮廓分析与坐标系 |
| [BpxFilletAlgo](Bpx/Algorithms/BpxFilletAlgo.md) | 平面面凸棱等半径圆角（精确圆柱过渡面） |
| [BpxChamferAlgo](Bpx/Algorithms/BpxChamferAlgo.md) | 平面面凸棱等距倒角（精确平面过渡面） |
| [BpxRevolutionAlgo](Bpx/Algorithms/BpxRevolutionAlgo.md) | 旋转建模：环边/接缝/极点/端盖规则 |

### 交换 `src/BpxIo`

| 类型 | 内容 |
| --- | --- |
| [BpxIoVersion](BpxIo/BpxIoVersion.md) | 交换模块版本入口 |
| [STEP 映射](BpxIo/Step/BpxSTEPMapping.md) | `BpxSTEPReader` / `BpxSTEPWriter` 与拓扑的映射 |

### 可视化 `src/BpxVisual`

| 类型 | 内容 |
| --- | --- |
| [BpxGlFunctions](BpxVisual/BpxGlFunctions.md) | 现代 GL 入口点函数表，零 GL 头文件依赖 |
| [BpxGlContext](BpxVisual/BpxGlContext.md) | 窗口与 3.3 core 上下文，PIMPL 隔离 GLFW |
| [BpxShaderProgram](BpxVisual/BpxShaderProgram.md) | GLSL 编译链接与 uniform 名称缓存 |
| [BpxMat4](BpxVisual/BpxMat4.md) | 列主序矩阵与向量工具，透视投影、观察矩阵 |
| [BpxVShape](BpxVisual/BpxVShape.md) | 任意形状一次收集折线、端点与三角网格 |
| [BpxVProperty](BpxVisual/BpxVProperty.md) | 单形状外观：颜色、线宽、面/边/顶点/网格线显隐 |
| [BpxOrbitCamera](BpxVisual/BpxOrbitCamera.md) | 轨道相机：屏幕轴旋转（背面不反）、中键平移、光标锚定缩放 |
| [BpxViewer](BpxVisual/BpxViewer.md) | 查看器，`Display(BpxVShape)` 与三键交互 |

### 工程说明

| 文档 | 内容 |
| --- | --- |
| [Tests/README.md](../Tests/README.md) | 用例矩阵、断言约定、通过准则与已知缺口 |
| [3rdparty/README.md](../3rdparty/README.md) | 外部依赖来源、FetchContent 封装与离线构建 |
| [LICENSE](../LICENSE) | MIT 许可原文 |

## 构建

```powershell
cmake -S . -B build -G "Visual Studio 18 2026" -A x64 -DLIBREPX_LINK_TYPE=STATIC
cmake --build build --config Debug --target bpx
cmake --build build --config Debug
ctest --test-dir build -C Debug --output-on-failure
```

静态/动态两种形态：

```powershell
# 静态库
cmake -S . -B build-static -G "Visual Studio 18 2026" -A x64 -DLIBREPX_LINK_TYPE=STATIC
cmake --build build-static --config Debug --parallel

# 动态库
cmake -S . -B build-shared -G "Visual Studio 18 2026" -A x64 -DLIBREPX_LINK_TYPE=SHARED
cmake --build build-shared --config Debug --parallel

# 测试
ctest --test-dir build-static -C Debug --output-on-failure
```

产物统一落在 `LIBREPX_OUTPUT_DIR`（默认工程根目录 `bin`）下，并按构建配置再分一层，
Debug 与 Release 互不覆盖：

```
bin/Debug/bpx.lib  bin/Debug/bpx.io.lib  bin/Debug/bpx.visual.lib  bin/Debug/test_BpxViewer.exe
bin/Release/...
```

分开的原因：多配置生成器下 Debug 与 Release 的 `.lib` 同名，钉在同一条路径会被后一次
构建覆盖，而 MSBuild 的增量检查只比对 obj 时间戳，于是链接期报 `LNK2038`
（`_ITERATOR_DEBUG_LEVEL` / `RuntimeLibrary` 不匹配）。图书馆与可执行文件同处
`bin/<Config>/` 也保证动态库模式下 DLL 就在 exe 旁边。

`LIBREPX_OUTPUT_DIR` 可改输出位置（其下仍按配置分层），`LIBREPX_LINK_TYPE` 切换链接形态。
为不同形态各留一份输出目录，避免静态 `.lib` 与导入库同名互相覆盖。

## 关键选项

| 选项 | 默认 | 说明 |
| --- | --- | --- |
| `LIBREPX_LINK_TYPE` | `STATIC` | 三个库的链接形态：`STATIC` / `SHARED` |
| `LIBREPX_OUTPUT_DIR` | 根目录 `bin` | 库与可执行文件的统一输出目录 |
| `LIBREPX_BUILD_TESTS` | 独立构建时 `ON` | 是否构建 GoogleTest 单元测试 |
| `LIBREPX_INSTALL` | 独立构建时 `ON` | 是否生成 install / export / `find_package` 规则 |
| `LIBREPX_WITH_GLVIEWER` | 独立构建时 `ON` | 是否构建 `bpx.visual` |
| `LIBREPX_GLFW_SOURCE_DIR` | 空 | 指向本地 GLFW 源码，离线构建用 |
| `LIBREPX_GTEST_TAG` | `v1.17.0` | FetchContent 拉取的 googletest 版本 |
| `LIBREPX_GTEST_SOURCE_DIR` | 空 | 指向本地 googletest 源码，离线构建用 |

`LIBREPX_INSTALL=OFF`、`LIBREPX_BUILD_TESTS=OFF` 后可作为纯库被父工程 `add_subdirectory` 引入。

## 作为依赖使用

```cmake
add_subdirectory(third_party/librepx)
target_link_libraries(my_app PRIVATE librepx::librepx)   # bpx + bpx.io
```

安装后走 `find_package`：

```powershell
cmake --install build-static --config Release --prefix D:/SDK/librepx
```

```cmake
find_package(librepx 0.1 CONFIG REQUIRED)
target_link_libraries(my_app PRIVATE librepx::librepx)
```

安装布局：`lib/bpx.lib`、`lib/bpx.io.lib`、`include/librepx/*.h`（扁平）、`lib/cmake/librepx/*`。
可视化头文件不安装，需要时自行链接 `librepx::bpx_visual`。

## 目录结构

```
CMakeLists.txt                根工程：选项、装配、安装/导出
cmake/                        全部 *.cmake 模块（Bpx 前缀驼峰：BpxModule / BpxModuleDir /
                              BpxOutputDir / BpxThirdParty / BpxConfig.cmake.in）
3rdparty/                     外部依赖清单：只有 CMakeLists.txt 与说明，模块在 cmake/
src/
├── Bpx/                      单库 bpx，子目录只分组不建库
│   ├── Foundation/           BpxCore、BpxRefCounted、BpxHandle、BpxResult
│   ├── Math/                 二维点/多边形与标量工具
│   ├── Geometry/             点/向量、曲线、平面 + 六种高级曲面
│   ├── Topology/             BpxTpShape 及其派生数据实体
│   ├── Shape/                BpxShape、八个类型化句柄、BpxTpGraph/Storage/Index
│   ├── Mesh/                 BpxIncrementalMesh 与各网格器
│   └── Algorithms/           求交、圆角/倒角、离散化、形状检查
├── BpxIo/                    单库 bpx.io（BPX / STEP / STL）
├── BpxTools/                 不产出库的宿主程序：view_Tool（人工上屏查看，不注册 CTest）
├── BpxExamples/              用法示例：BpxDemo_<功能名>.cpp，每文件一个可执行文件
└── BpxVisual/                单库 bpx.visual（BpxVShape、BpxVProperty、BpxOrbitCamera、BpxViewer）
Tests/                        GoogleTest 用例（按 src 模块镜像分目录）+ Cad/ 样例 + CTest 集成
doc/                          按 src 模块镜像分目录的详细文档 + BPX.md
bin/                          产物落地目录（已 gitignore）
```

划分原则：**按职责分目录，按发布单位分库**。`Bpx` 下的子目录不是链接单位，源文件全部编进
同一个 `bpx` 目标；只有需要被独立引用、独立裁剪的部分才单独成库。第三方依赖只落在使用它的
库里，GLFW 与 OpenGL 只 PRIVATE 链接到 `bpx.visual`。

## 测试基线

**51 个测试源文件、475 条 gtest 用例，`build` 的 Debug 配置 100% 通过；
其中 3 条 ViewerWindow GPU 用例默认跳过。**
测试源码与 `src` 同一个模块结构（`Tests/Bpx/<模块>/`、`Tests/BpxIo/`、`Tests/BpxVisual/`），
文件名仍是 CTest 目标名；样例件放在 `Tests/Cad/`（`LIBREPX_TEST_DATA_DIR`）。

窗口用例需要真实 GL 上下文，用环境变量显式开启：

```powershell
$env:LIBREPX_RUN_WINDOW_TESTS = "1"
.\bin\Debug\test_BpxViewer.exe
```

需要人工上屏查看模型时用 `src/BpxTools/view_Tool`（例如 `.\bin\Debug\view_Tool.exe --headless`），
它不参与 CTest。

用例矩阵与断言约定见 [Tests/README.md](../Tests/README.md)。
