# librepx

自包含的 B-rep 内核：解析几何与拓扑、实体造型、三角网格划分、STEP／STL／BPX 读写与 OpenGL 查看器；算法全部自实现，不依赖任何第三方几何内核。

- C++17，Windows（MSVC）与 Linux（GCC、Clang）可构建
- 三个库：`bpx`（核心）、`bpx.io`（交换）、`bpx.visual`（OpenGL 查看器），静态/动态由一条选项切换
- 提供 `find_package(librepx CONFIG)` 导出，上层工程可直接消费
- 所有二进制集中在 `LIBREPX_OUTPUT_DIR`（默认工程根目录 `bin`）下，按配置分层
- GPLv3 许可（GNU General Public License v3.0）

## 三个产物

| 库 | 目标名 | 别名 | 内涵 | 依赖 |
| --- | --- | --- | --- | --- |
| `bpx` | `bpx` | `librepx::bpx` | 几何、拓扑、句柄、建模器、网格、算法 | 无 |
| `bpx.io` | `bpx_io` | `librepx::bpx_io` | 文件交换：BPX / STEP / STL | `bpx` |
| `bpx.visual` | `bpx_visual` | `librepx::bpx_visual` | 现代 OpenGL 线框 + 实心面查看器 | `bpx`、GLFW、系统 OpenGL |

依赖单向向下：`bpx.io` 与 `bpx.visual` 使用 `bpx` 的类型，`bpx` 不知道它们存在。
`librepx::librepx` 是伞形目标，聚合 `bpx` 与 `bpx.io`，不含实体产物。

## 快速开始

```powershell
cmake -S . -B build -G "Visual Studio 18 2026" -A x64 -DLIBREPX_LINK_TYPE=STATIC
cmake --build build --config Debug
ctest --test-dir build -C Debug --output-on-failure
```

产物落在 `bin/<Config>/`（`LIBREPX_OUTPUT_DIR` 可改）。作为依赖使用：

```cmake
add_subdirectory(third_party/librepx)
target_link_libraries(my_app PRIVATE librepx::librepx)   # bpx + bpx.io
```

## 文档

详细说明（模块与依赖方向、命名契约、所有权模型、构建选项、依赖接入、目录结构、
测试基线）统一放在 [doc/BPX.md](doc/BPX.md)。文档目录按 `src` 的模块结构镜像排布，
一个类型一份文档，文件名即类型名：

| 文档 | 内容 |
| --- | --- |
| [doc/BPX.md](doc/BPX.md) | 架构总览、命名与所有权、构建选项、依赖接入、目录结构、测试基线 |
| [doc/Bpx/Foundation/BpxNs.md](doc/Bpx/Foundation/BpxNs.md) | 模块 ↔ 命名空间映射（一模块一扁平命名空间，禁止嵌套） |
| [doc/Bpx/](doc/Bpx) | 核心库：Foundation / Geometry / Topology / Shape / Modeling / Mesh / Algorithms |
| [doc/BpxIo/](doc/BpxIo) | 交换库：版本入口、STEP 映射 |
| [doc/BpxVisual/](doc/BpxVisual) | 可视化库：GL 封装、形状烘焙、属性、相机、查看器 |
| [Tests/README.md](Tests/README.md) | 用例矩阵、断言约定、通过准则与已知缺口（目录同样镜像 `src`） |
| [3rdparty/README.md](3rdparty/README.md) | 外部依赖来源、FetchContent 封装与离线构建 |

## 许可

GNU General Public License v3.0，全文见 [LICENSE](LICENSE)，
许可证原文出处 <https://www.gnu.org/licenses/gpl-3.0.html>。

Copyright (C) 2026 ckyx。本程序是自由软件：你可以依据自由软件基金会发布的
GNU 通用公共许可证（第 3 版，或你选择的任何更新版本）条款重新分发和/或修改它。
本程序按"原样"分发，不附带任何担保。详见 LICENSE。
