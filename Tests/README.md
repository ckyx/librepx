# librepx 测试文档

本文件是 librepx 单元测试的说明：覆盖范围、运行方式、用例矩阵、断言约定、通过准则、
已知缺口与维护流程。**改动被测代码后，请先读第 10 节再动手。**

当前基线：**48 个测试源文件、450 条 CTest 记录（449 个 gtest 用例 + 1 条端到端示例），
`build-refactor` 的 Debug 配置 100% 通过；其中 3 条 ViewerWindow GPU 用例默认跳过。**

---

## 1. 测试范围与分层

| 层级 | 内容 | 状态 |
| --- | --- | --- |
| 单元测试 | 每个 Bpx 类的构造、访问器、值语义、数值精度、边界与异常路径 | 已建立 |
| 接口契约测试 | `BpxCurve3d` / `BpxSurface3d` 多态、Clone、虚析构、`ParameterDomain` | 已建立 |
| 拓扑/所有权测试 | 句柄拥有/借用、图令牌 `IsSame`、跨图组合、Storage/Index | 已建立 |
| 建模链路测试 | 点列与 BREP 两种 Maker 路径、闭合线框、壳/体/复合体 | 已建立 |
| 可视化测试 | `BpxVShape`/`BpxMeshBuilder` 的平面裁剪与曲面参数采样 | 已建立 |
| 构建形态验证 | 静态库 / 动态库两种链接形态 | 手工验证 |
| 安装/消费验证 | `find_package(librepx CONFIG)` 后能否编译运行 | 手工验证（见第 9 节） |
| Exchange / Algorithms | STEP 读入、网格重建 | 未建立（占位模块） |
| 性能/内存 | 大规模点云、ASan/Valgrind | 未建立 |

命名空间统一使用 `Bpx` 前缀：类型带 `Bpx`，方法/成员/变量不带
（`CreateVertex`、`FindEdge`、`m_NextVertexId`）。数据实体用 `BpxTp` 前缀
（`BpxTpVertex`），类型化句柄用 `BpxVertex`。

---

## 2. 目录与文件

测试目标由 `Tests/CMakeLists.txt` 以 `CONFIGURE_DEPENDS` 的 GLOB 自动登记：

```
Tests/
├── CMakeLists.txt
├── test_BpxAdvancedSurfaces.cpp     # 25 条：Bézier/NURBS/圆柱/球/圆环/旋转面 + Project
├── test_BpxCoEdge.cpp               # 12 条 + 5 条 static_assert
├── test_BpxCurve3d.cpp              #  4 条 + 2 条 static_assert
├── test_BpxEdge.cpp                 # 13 条 + 4 条 static_assert
├── test_BpxHandle.cpp               #  9 条：拥有/借用/计数/移动/转换
├── test_BpxIncrementalMesh.cpp      #  8 条：平面三角化
├── test_BpxLine3d.cpp               # 12 条
├── test_BpxMakeCompound.cpp              # 4 条：复合体跨图装配、空列表、空子形状、结果保活
├── test_BpxMakeExtrusion.cpp             # 拉伸链（用 TestShapes.h 装配截面与结果壳）
├── test_BpxMesh.cpp                 #  8 条 + 3 条 static_assert
├── test_BpxPlaneSurface.cpp         # 19 条 + 7 条 static_assert
├── test_BpxPoint3d.cpp              # 17 条
├── test_BpxResult.cpp               #  2 条
├── test_BpxShape.cpp                # 10 条：IsSame/IsEqual 与方向语义
├── test_BpxSolid.cpp                # 13 条 + 9 条 static_assert
├── test_BpxSurfaceTessellation.cpp  #  9 条：平面最少三角形 / 曲面面积（解析、积分参考）/ 孔洞扣面积 / 只吃 LinearDeflection / 参数域口径
├── test_BpxTopoIndex.cpp            # 13 条 + 5 条 static_assert
├── test_BpxTopoStorage.cpp          # 17 条 + 4 条 static_assert
├── test_BpxVector3d.cpp             # 19 条
├── test_BpxVertex.cpp               # 11 条
├── test_BpxViewer.cpp               #  4 条（后三条默认 SKIP；未启用 visual 时 1 条占位）
├── test_BpxVShape.cpp               # 14 条
├── test_BpxOrbitCamera.cpp         # 10 条：屏幕轴旋转 / 中键平移 / 光标锚定缩放 / 距离夹紧
├── test_BpxWire.cpp                 # 16 条 + 5 条 static_assert
├── test_Main.cpp                    # 端到端示例（Vertex→…→Solid 立方体 + 显示）
└── README.md
```

命名约定：**`Tests/test_<被测类型>.cpp`，文件名即测试目标名**。新增测试文件后直接
build 即自动登记，无需改 CMake 清单；只有需要 `bpx.visual` 的目标要在
`Tests/CMakeLists.txt` 的可视化正则里登记（例如 `BpxSurfaceTessellation`）。

`test_Main` 自带 `main()`，不接 gtest，按“跑完且退出码为 0”注册为一条 `smoke` 测试；
默认只装配/三角化并打印规模，设置 `LIBREPX_RUN_WINDOW_TESTS=1` 才会打开查看器窗口。

---

## 3. 依赖

| 依赖 | 版本 | 说明 |
| --- | --- | --- |
| GoogleTest | v1.17.0（`-DLIBREPX_GTEST_TAG=` 可改） | 见下获取顺序 |
| C++ 标准 | C++17 | 全局强制，测试同样 |
| CMake | ≥ 3.16 | — |
| 编译器 | MSVC（VS 2026）/ GCC / Clang | — |

GoogleTest 获取优先级：

1. `-DLIBREPX_GTEST_SOURCE_DIR=<本地 googletest 源码>`（离线）；
2. `find_package(GTest)` 命中系统版本；
3. `FetchContent` 从 GitHub 拉取 `LIBREPX_GTEST_TAG`。

gtest 始终以静态库构建，避免 Windows 上 ctest 还要配 PATH 找 `gtest.dll`。

---

## 4. 构建

当前工作树使用 `build-refactor`，产物在 `out-refactor/<Config>`：

```powershell
# 配置（静态库；动态库只改 LIBREPX_LINK_TYPE=SHARED）
cmake -S . -B build-refactor -G "Visual Studio 18 2026" -A x64 -DLIBREPX_LINK_TYPE=STATIC

# 只构建核心库
cmake --build build-refactor --config Debug --target bpx

# 构建全部测试目标
cmake --build build-refactor --config Debug

# 只构建某个测试
cmake --build build-refactor --config Debug --target test_BpxMakeExtrusion
```

其它生成器：

```powershell
cmake -S . -B build-ninja -G Ninja -DCMAKE_BUILD_TYPE=Debug
cmake --build build-ninja
```

产物统一落在 `LIBREPX_OUTPUT_DIR`（默认根目录 `bin`；本工作树为 `out-refactor`）
下按配置分层。测试 exe 与 `bpx.dll`、`bpx.io.dll` 同目录，动态库模式无需配置 PATH。
Debug 与 Release 分开可避免同名 `.lib` 覆盖后触发 `LNK2038`。

---

## 5. 运行测试

```powershell
# 全量（VS 多配置生成器必须带 -C）
ctest --test-dir build-refactor -C Debug --output-on-failure

# 按被测类过滤
ctest --test-dir build-refactor -C Debug -R "BpxEdge"
ctest --test-dir build-refactor -C Debug -R "BpxSurface|AdvancedSurfaces"

# 只看失败 / 重跑上次失败 / 显示细节
ctest --test-dir build-refactor -C Debug --rerun-failed --output-on-failure
ctest --test-dir build-refactor -C Debug -V

# 直接跑某个可执行（gtest 原生参数；产物在 out-refactor\Debug）
.\out-refactor\Debug\test_BpxEdge.exe --gtest_filter=EdgeValidation.*
.\out-refactor\Debug\test_BpxSurfaceTessellation.exe --gtest_list_tests
```

注册方式为 `gtest_discover_tests(DISCOVERY_MODE PRE_TEST)`：每条 `TEST` 在 CTest 中
各自成为一个条目，失败可精确定位到用例名。

窗口用例需要真实 GL 上下文，默认 SKIP；用环境变量显式开启：

```powershell
$env:LIBREPX_RUN_WINDOW_TESTS = "1"
ctest --test-dir build-refactor -C Debug -R ViewerWindow --output-on-failure
```

`test_Main` 默认只装配/三角化并打印规模；设置 `LIBREPX_RUN_WINDOW_TESTS=1` 才会打开
查看器窗口。CTest 把它注册为 smoke，不需要额外的 headless 变量。

---

## 6. 用例矩阵

完整用例名以源码为准；下表按文件汇总覆盖点。

| 文件 | 重点 |
| --- | --- |
| `test_BpxPoint3d` | 坐标保存、负零/大数、欧氏距离、NaN/Inf 传播 |
| `test_BpxVector3d` | 模长、数乘、加减、叉积、单位化（零向量原样返回） |
| `test_BpxLine3d` | `O+t·D`、零方向拒绝、Clone、参数区间外延 |
| `test_BpxBezier3d` | Bernstein/de Casteljau、端点/次数、Clone、非法控制点 |
| `test_BpxCurve3d` | 抽象基类多态、Clone、虚析构 |
| `test_BpxPlaneSurface` | 平面参数方程、平行阈值、法向、Clone、接口签名 |
| `test_BpxAdvancedSurfaces` | Bézier/NURBS/圆柱/球/圆环/旋转面的点、单位法向、Clone、构造校验；Bézier/NURBS 的 Project 往返与离面点拒绝 |
| `test_BpxHandle` | 拥有/借用计数、移动/赋值、DownCast、`Release`、`BpxMakeHandle` |
| `test_BpxVertex` | 顶点构造、Id 0、拷贝值语义、Reverse 空操作 |
| `test_BpxEdge` | 参数区间、端点容差、方向交换、Clone 禁令 |
| `test_BpxCoEdge` | 四向组合的起止顶点、边的拥有句柄、Id 校验 |
| `test_BpxWire` | 拥有/借用 `AddCoEdge`、连通/闭合、Reverse、地址稳定性 |
| `test_BpxTopoStorage` | Id 指派、几何/拓扑所有权、删除语义、跨 Storage 归属 |
| `test_BpxTopoIndex` | 边→CoEdge、边→面、去重、封闭流形判定、索引绑定 |
| `test_BpxShape` | 类型/方向、IsSame/IsEqual、空形状、基类指针 |
| `test_BpxSolid` | 外壳/内壳、封闭性判定、地址稳定、非拷贝/移动 |
| `test_BpxIncrementalMesh` | 平面三角化、节点/三角形数量、签名缓存 |
| `test_BpxVShape` | 折线/端点/网格数量、网格边界线框、公共边去重、Rebuild、参数校验、显示属性默认值与持久性 |
| `test_BpxMesh` | 三角汤不变量、法向单位、绕序、壳/体合并 |
| `test_BpxSurfaceTessellation` | 显示网格与 `BpxIncrementalMesh` 逐三角形一致、圆柱半 patch/球面 patch 面积对账、孔洞扣面积、Bézier patch、平面回归、Project 往返、ParameterDomain |
| `test_BpxViewer` | 选项默认值；隐藏上下文/线框/实心两帧（默认 SKIP） |
| `test_BpxOrbitCamera` | 取景距离公式、背面拖动方向一致、标架正交、中键平移尺度、锚点缩放屏幕位置不变、距离夹紧 |
| `test_Main` | Vertex→Edge→Wire→Face→Shell→Solid 自底向上立方体 + 显示 |

关键补充：

- **身份**：`BpxMakers.CrossGraphIdentityUsesGraphToken` 证明两个 Maker 各自图中的
  Id 1 顶点不相等，而同一图内同一实体仍 `IsSame`。
- **BREP 链**：`BpxMakers.Brep*` 覆盖顶点→边→线框→面→壳→体与跨图 Compound。
- **曲面网格/裁剪**：`test_BpxSurfaceTessellation` 用 `BpxCylinderSurface`/`BpxSphereSurface`
  + 闭合线框建面，校验三角形数 > 0、位置有限、法向长度 1（1e-6）；半圆柱/球面/Bézier
  patch 的裁剪后三角形数明显少于整张 patch，孔洞内环会再减少格子，全参数域线框接近
  未裁剪计数；`test_BpxAdvancedSurfaces` 另有 Bézier/NURBS 的 `Project` 往返与离面点
  拒绝用例，`test_BpxSurfaceTessellation` 覆盖解析曲面的反算与周期标志。
- **平面 regression**：矩形平面面仍为 2 个三角形、6 个顶点、+Z 法向。

---

## 7. 断言约定

- **精确相等** `EXPECT_DOUBLE_EQ`：同一表达式重复计算、整数可精确表示、零/负零、拷贝值。
- **近似比较** `EXPECT_NEAR`：默认 `kTol = 1e-12`；解析曲面点/法向 1e-9；
  NURBS/旋转面的有限差分法向 1e-5。
- **float 例外**：可视化数据（位置/法向）是 `float`，允许 `EXPECT_NEAR` 用 1e-6。
  库本体的几何断言仍全部用 `double`。
- 异常路径统一 `EXPECT_THROW(..., std::invalid_argument)`，只断言类型，不绑定文案。
- 前置条件用 `ASSERT_*`；记录“当前如此、并非缺陷”的行为时注释写明“行为记录”。
- 用例不使用随机数与系统时间，保证失败可复现。

---

## 8. 通过准则

一次提交/合并必须同时满足：

1. `ctest` 退出码 0，`100% tests passed, 0 tests failed`；
2. 新增/修改的公开 API 同步更新 `doc/` 或本文件；
3. `/W4` 构建无新增 `warning C4xxx`（当前基线 0 告警）；
4. 静态库与动态库至少各跑一次全量用例（发布前）；
5. 安装后的 `find_package` 消费验证可编译运行（发布前）。

当前基线：**48 个测试源文件、450 条 CTest（449 gtest + 1 smoke），3 条窗口用例 SKIP。**

---

## 9. 安装与消费验证

```powershell
cmake --install build-refactor --config Debug --prefix D:/SDK/librepx
```

独立 consumer 工程：

```cmake
cmake_minimum_required(VERSION 3.16)
project(consumer LANGUAGES CXX)
find_package(librepx 0.1 CONFIG REQUIRED)
add_executable(consumer main.cpp)
target_link_libraries(consumer PRIVATE librepx::librepx)
```

验收点：头文件以扁平方式安装（`#include "BpxPoint3d.h"` 直接可用）、DLL 与导入库齐备、
`librepxConfig.cmake` 可被 `find_package` 找到、`librepx::librepx` 伞形目标带出
`bpx` 与 `bpx.io`。

---

## 10. 维护流程

### 新增一个类的测试

1. 在 `Tests/` 新建 `test_<类名>.cpp`（含 `<gtest/gtest.h>` 与被测头文件）；
2. Suite 名 = 类名去 `Bpx` 前缀 + 语义后缀（如 `SurfaceTessellation`），用例名写清断言点；
3. build 一次（`CONFIGURE_DEPENDS` 自动重扫并登记目标）；
4. 若目标需要 `bpx_visual`，在 `Tests/CMakeLists.txt` 的可视化正则中登记；
5. 回到第 6 节补充覆盖点。

### 新增代码目录与新增库

- 只是新增一组数据或算法：在 `src/Bpx` 下建目录，把目录名加进
  `src/Bpx/CMakeLists.txt` 的 `LIBREPX_BPX_SUBDIRS`，源文件自动并进 `bpx`。
- 确实要新增可独立裁剪的库：在 `src/` 下建目录，写 `librepx_add_module(...)`，
  再到 `src/CMakeLists.txt` 里 `add_subdirectory` 一次。

### 切换静态 / 动态

只改 `LIBREPX_LINK_TYPE`，两种形态都跑一遍 `ctest`。

---

## 11. 已知缺口

| 缺口 | 影响 | 建议 |
| --- | --- | --- |
| 无内存检查（ASan / Valgrind / MSVC ASan） | 悬垂/越界只能靠语义用例间接发现 | CI 增加 ASan 配置 |
| 无性能基准 | 大点云/网格下的退化不可见 | 单独 `benchmarks/` + Google Benchmark |
| `Distance2()` 命名与语义（欧氏距离）不一致 | 易被误读为平方距离 | 重命名或加兼容包装，用例随改名同步 |
| 复合体拥有句柄可构造引用环 | 计数无法归零，泄漏 | 调用方避免成环；后续可加环检测 |
| `BpxTpStorage::Clear()` 复位 Id 但不换图令牌 | Clear 前存活句柄与 Clear 后同号实体可能 `IsSame` | Clear 后不要复用旧句柄；或 Clear 时轮换令牌 |
| 非平面面裁剪是格子级（不做部分格子裁剪） | 边界锯齿/多保留一格，投影失败时退回整张 patch | 后续引入曲面 CDT/精确裁剪 |
| NURBS/旋转面法向为有限差分 | 边界附近精度下降，退化点返回零向量 | 需要时改解析导数 |
| 曲面参数域接缝顶点重复 | 顶点数偏多，无焊接/索引 | 需要时按坐标散列焊接 |
| Exchange / Algorithms 为占位模块 | STEP 读入、网格重建无测试保护 | 实现后新增 `test_BpxStepReader.cpp` 等 |

---

## 12. 常见问题

| 现象 | 原因 | 处理 |
| --- | --- | --- |
| `No tests were found` | VS 多配置生成器未带 `-C Debug` | 加 `-C Debug` |
| 测试启动报缺 `bpx.dll` | 动态库模式、DLL 不在 exe 旁 | 直接跑输出目录里的 exe；手工搬 exe 时连 DLL 一起 |
| configure 卡在 FetchContent | 无法访问 GitHub | `-DLIBREPX_GTEST_SOURCE_DIR=<本地 googletest>` |
| `gtest_discover_tests` 找不到可执行 | `PRE_TEST` 模式下未先 build | 先 `cmake --build` 再 `ctest` |
| 新增源文件未进构建 | 未触发重新 configure | 再跑一次 configure；GLOB 带 `CONFIGURE_DEPENDS` |
| 新增可视化测试链接失败 | 目标名未匹配 `Tests/CMakeLists.txt` 的可视化正则 | 把目标名加进该正则 |
| `warning C4251`（dll 接口导出 STL 成员） | Windows 动态库常见 | 已由 `librepx_enable_warnings()` 抑制；新增 STL 成员时复核 |
| 改了头文件但消费方仍用旧符号 | 安装目录未更新 | 重新 `cmake --install` |
| 消费方源码含中文注释时出现 `C2059` 级联报错 | MSVC 按代码页 936 解码 UTF-8 | 消费方工程加 `/utf-8` |
