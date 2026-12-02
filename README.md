# librepx

自包含的 BREP 库：几何与拓扑实体、侵入式句柄所有权、BREP 建模器、网格重建与线框/曲面可视化，**不依赖 OCCT**，服务于激光冲击成形 / 焊接变形仿真链路。

- C++17，Windows（MSVC）与 Linux（GCC、Clang）可构建
- 只产出三个库：`bpx`、`bpx.io`、`bpx.visual`，静态与动态由一条选项切换
- 提供 `find_package(librepx CONFIG)` 导出，上层工程可直接消费
- 所有二进制集中在 `LIBREPX_OUTPUT_DIR`（默认工程根目录 `bin`）下，按配置分层
- MIT 许可

本文件只做导览。每类一份详细文档，见下方索引。

## 三个产物

| 库 | 目标名 | 别名 | 内涵 | 依赖 |
| --- | --- | --- | --- | --- |
| `bpx.lib` / `bpx.dll` | `bpx` | `librepx::bpx` | 核心：几何、拓扑、句柄、建模器、网格 | 无 |
| `bpx.io.lib` / `bpx.io.dll` | `bpx_io` | `librepx::bpx_io` | 文件交换（当前为版本占位） | `bpx` |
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
├── Modeling/      BpxMakeShape 基类 + BpxMakeExtrusion + BpxMakeCompound  BpxNsModeling
├── Mesh/          BpxIncrementalMesh、各网格器、BpxBandGridMesher       BpxNsMesh
└── Algorithms/    求交、离散化、重建                                   BpxNsAlgorithms
src/BpxIo/      BPX / STEP / STL 读写                                  BpxNsIo
src/BpxVisual/  BpxViewer、BpxVShape、GL 封装                      BpxNsVisual
```

一个模块一个命名空间，名字固定为 `BpxNs` + 模块名（见 `src/Bpx/Foundation/BpxNs.h`
与 `doc/BpxNamespaces.md`）。**所有命名空间都是扁平顶层，不嵌套**：模块内部的实现细节
另占顶层 `BpxNsMeshDetail`，不存在 `BpxNsMesh::detail` 这种两级名字。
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

src/Bpx/Modeling 只有三个类：基类 BpxMakeShape、拉伸 BpxMakeExtrusion、复合体 BpxMakeCompound。

| 类 | 产物 | 构造参数 |
| --- | --- | --- |
| BpxMakeExtrusion | BpxResult&lt;BpxSolid&gt; | (profile, direction, height)、(profile, displacement) |
| BpxMakeCompound | BpxResult&lt;BpxCompound&gt; | (shapes)（允许跨图，拥有句柄） |

BpxMakeShape 提供 Shape()（BpxShape 副本）与泛型 Make()（BpxResult<BpxShape>），
派生类各自内联类型化 Make()。

中间的顶点/边/线框/面/壳/体不再各写一个 Maker：直接用 BpxTpStorage::CreateVertex /
CreateEdge / CreateCoEdge / CreateWire / CreateFace / CreateShell / CreateSolid 现场装配，
外层包 BpxShape。测试里需要一步到位的点列装配时用 Tests/TestShapes.h 的同名夹具。
详见 [doc/BpxMakeShape.md](doc/BpxMakeShape.md)。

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
供可视化等上层做参数采样。详见 [doc/BpxSurface3d.md](doc/BpxSurface3d.md) 与
[doc/BpxAdvancedSurfaces.md](doc/BpxAdvancedSurfaces.md)。

## 可视化

`BpxVShape(BpxShape shape, int segmentsPerEdge = 16, double linearDeflection = 0.1)`
一次性烘好折线、端点与三角网格。三角化全部交给 Mesh 层（`BpxIncrementalMesh` 按面类型
选择网格器：平面方格、曲面参数域、带孔裁剪），再把 `BpxMesh` 经 `BpxMeshToGl` 转成
`BpxGlMesh`；面的显示线框直接取三角网格的边界边，与着色面严丝合缝。详见
[doc/BpxVShape.md](doc/BpxVShape.md) 与 [doc/BpxMesh.md](doc/BpxMesh.md)。

`Tests/test_Main.cpp` 是端到端示例，按 Vertex → Edge → Wire → Face → Shell → Solid
自底向上装配一个立方体并上屏；设置 `LIBREPX_RUN_WINDOW_TESTS=1` 后窗口类用例才会
真正创建 GL 上下文。

## 文档索引

### 公共基础 `src/Bpx/Foundation`

| 类型 | 内容 |
| --- | --- |
| [BpxHandle](doc/BpxHandle.md) | 侵入式引用计数句柄、借用标签、图令牌与所有权约定 |

### 几何 `src/Bpx/Geometry`

| 类型 | 内容 |
| --- | --- |
| [BpxPoint3d](doc/BpxPoint3d.md) | 三维点，距离与 1e6 mm 量级数值边界 |
| [BpxVector3d](doc/BpxVector3d.md) | 三维向量，模长、归一化与叉积 |
| [BpxCurve3d](doc/BpxCurve3d.md) | 参数曲线抽象基类（`Value` / `Clone`） |
| [BpxLine3d](doc/BpxLine3d.md) | 无限直线 `P(t)=O+t·D` |
| [BpxBezier3d](doc/BpxBezier3d.md) | 任意次 Bézier 曲线，de Casteljau 求值 |
| [BpxSurface3d](doc/BpxSurface3d.md) | 参数曲面基类：Value / Normal / Clone / ParameterDomain |
| [BpxPlaneSurface](doc/BpxPlaneSurface.md) | 参数平面，法向恒定 |
| [高级曲面](doc/BpxAdvancedSurfaces.md) | Bézier / NURBS / 圆柱 / 球 / 圆环 / 旋转曲面 |

### 拓扑与形状 `src/Bpx/Topology`、`src/Bpx/Shape`

| 类型 | 内容 |
| --- | --- |
| [BpxVertex](doc/BpxVertex.md) | 类型化顶点句柄与 `BpxTpVertex` 数据实体 |
| [BpxEdge](doc/BpxEdge.md) | 类型化边句柄、参数区间与端点一致性 |
| [BpxCoEdge](doc/BpxCoEdge.md) | 边在一次使用中的身份，方向叠加 |
| [BpxWire](doc/BpxWire.md) | 有序 CoEdge 链，连通/闭合判定 |
| [BpxSolid](doc/BpxSolid.md) | 体外壳/内壳句柄、封闭流形校验 |
| [BpxCompound](doc/BpxCompound.md) | 复合体，拥有句柄、允许跨图 |
| [BpxTpStorage](doc/BpxTpStorage.md) | 内部实体表、图令牌与创建接口 |
| [BpxTpIndex](doc/BpxTpIndex.md) | 内部邻接索引与封闭流形判定 |

### 建模 `src/Bpx/Modeling`

| 类型 | 内容 |
| --- | --- |
| [BpxMakeShape](doc/BpxMakeShape.md) | BpxMakeShape 基类、BpxMakeExtrusion、BpxMakeCompound |

### 交换 `src/BpxIo`

| 类型 | 内容 |
| --- | --- |
| [BpxIoVersion](doc/BpxIoVersion.md) | 交换模块版本入口，当前为占位实现 |

### 可视化 `src/BpxVisual`

| 类型 | 内容 |
| --- | --- |
| [BpxGlFunctions](doc/BpxGlFunctions.md) | 现代 GL 入口点函数表，零 GL 头文件依赖 |
| [BpxGlContext](doc/BpxGlContext.md) | 窗口与 3.3 core 上下文，PIMPL 隔离 GLFW |
| [BpxShaderProgram](doc/BpxShaderProgram.md) | GLSL 编译链接与 uniform 名称缓存 |
| [BpxMat4](doc/BpxMat4.md) | 列主序矩阵与向量工具，透视投影、观察矩阵 |
| [BpxVShape](doc/BpxVShape.md) | 任意形状一次收集折线、端点与三角网格，并持有 `BpxVProperty` 外观 |
| [BpxVProperty](doc/BpxVProperty.md) | 单形状外观：颜色、线宽、面/边/顶点/网格线显隐 |
| [BpxOrbitCamera](doc/BpxOrbitCamera.md) | 轨道相机：屏幕轴旋转（背面不反）、中键平移、光标锚定缩放 |
| [BpxMesh](doc/BpxMesh.md) | 面/壳/实体三角化成三角汤（平面裁剪 + 曲面参数采样） |
| [BpxViewer](doc/BpxViewer.md) | 查看器，`Display(BpxVShape)` 与轨道相机 |

### 工程说明

| 文档 | 内容 |
| --- | --- |
| [Tests/README.md](Tests/README.md) | 用例矩阵、断言约定、通过准则与已知缺口 |
| [3rdparty/README.md](3rdparty/README.md) | 外部依赖来源、FetchContent 封装与离线构建 |
| [LICENSE](LICENSE) | MIT 许可原文 |

## 构建

当前工作树使用的构建目录是 `build-refactor`，产物落在 `out-refactor/<Config>`：

```powershell
cmake -S . -B build-refactor -G "Visual Studio 18 2026" -A x64 -DLIBREPX_LINK_TYPE=STATIC
cmake --build build-refactor --config Debug --target bpx
cmake --build build-refactor --config Debug
ctest --test-dir build-refactor -C Debug --output-on-failure
```

静态/动态、不同生成器的完整选项如下：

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

`LIBREPX_OUTPUT_DIR` 可改输出位置（其下仍按配置分层），`LIBREPX_LINK_TYPE` 切换链接形态。为不同形态各留一份输出目录，避免静态 `.lib` 与导入库同名互相覆盖。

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

安装布局：`lib/bpx.lib`、`lib/bpx.io.lib`、`include/librepx/*.h`（扁平）、`lib/cmake/librepx/*`。可视化头文件不安装，需要时自行链接 `librepx::bpx_visual`。

## 目录结构

```
CMakeLists.txt                根工程：选项、装配、安装/导出
cmake/                        全部 *.cmake 模块（Bpx 前缀驼峰：BpxModule / BpxModuleDir /
                              BpxOutputDir / BpxThirdParty / BpxConfig.cmake.in）
3rdparty/                     外部依赖清单：只有 CMakeLists.txt 与说明，模块在 cmake/
src/
├── Bpx/                      单库 bpx，子目录只分组不建库
│   ├── Foundation/           BpxCore、BpxRefCounted、BpxHandle、BpxResult
│   ├── Geometry/             点/向量、曲线、平面 + 六种高级曲面
│   ├── Topology/             BpxTpShape 及其派生数据实体
│   ├── Shape/                BpxShape、八个类型化句柄、BpxTpGraph/Storage/Index
│   ├── Modeling/             BpxMakeShape 基类、BpxMakeExtrusion、BpxMakeCompound
│   ├── Mesh/                 BpxIncrementalMesh（平面三角化）
│   └── Algorithms/           求交、离散化、重建（占位）
├── BpxIo/                    单库 bpx.io
└── BpxVisual/                单库 bpx.visual（BpxVShape、BpxVProperty、BpxOrbitCamera、BpxViewer）
Tests/                        GoogleTest 用例与 CTest 集成
doc/                          按类型逐个一份的详细文档
out-refactor/                 当前 build-refactor 的产物落地目录（已 gitignore）
```

划分原则：**按职责分目录，按发布单位分库**。`Bpx` 下的子目录不是链接单位，源文件全部编进同一个 `bpx` 目标；只有需要被独立引用、独立裁剪的部分才单独成库。第三方依赖只落在使用它的库里，GLFW 与 OpenGL 只 PRIVATE 链接到 `bpx.visual`。

## 测试基线

**48 个测试源文件、450 条 CTest 记录（449 个 gtest 用例 + 1 条端到端示例 `test_Main`），
当前 `build` 的 Debug 配置 100% 通过；其中 3 条 ViewerWindow GPU 用例默认跳过。**

窗口用例需要真实 GL 上下文，用环境变量显式开启：

```powershell
$env:LIBREPX_RUN_WINDOW_TESTS = "1"
.\out-refactor\Debug\test_BpxViewer.exe
```

`test_Main` 是端到端示例：按 Vertex → Edge → Wire → Face → Shell → Solid 自底向上装配
立方体，默认只装配、三角化并打印规模；设置 `LIBREPX_RUN_WINDOW_TESTS=1` 后才会打开
查看器窗口（Esc 关闭）。CTest 把它注册为一条 `smoke` 测试。

用例矩阵与断言约定见 [Tests/README.md](Tests/README.md)。

## 许可

MIT，见 [LICENSE](LICENSE)。
