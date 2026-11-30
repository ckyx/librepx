# 3rdparty 外部依赖

本目录集中管理第三方依赖，librepx 其余代码不直接访问网络，也不在模块里硬写依赖路径。

## 当前依赖

| 依赖 | 版本 | 用途 | 许可证 | 引入方式 |
| --- | --- | --- | --- | --- |
| GLFW | 3.4 | 窗口与 OpenGL 上下文，并提供 glfwGetProcAddress 用于加载现代 GL 入口 | zlib/libpng | FetchContent，GitHub 拉取 |
| OpenGL | 系统提供 | 驱动入口与链接库，Windows 上是 opengl32 | 系统组件 | find_package(OpenGL) |

现代 GL 的函数表由 librepx 自己实现，见 `src/BpxVisual/BpxGlFunctions.h`，因此没有引入 GLEW 或 GLAD，
也就不需要 Python 与代码生成步骤。

## 联网构建

默认行为，只要机器能访问 GitHub 即可：

```powershell
cmake -S . -B build -G "Visual Studio 18 2026" -A x64 -DLIBREPX_WITH_GLVIEWER=ON
```

## 离线或内网构建

用于无法访问外网的机器，先准备依赖源码目录，再把它告诉 CMake：

```powershell
cmake -S . -B build -G "Visual Studio 18 2026" -A x64 `
      -DLIBREPX_WITH_GLVIEWER=ON `
      -DLIBREPX_GLFW_SOURCE_DIR=D:/3rdparty/glfw
```

`-DLIBREPX_<依赖名大写>_SOURCE_DIR=` 是通用约定，依赖名与 `librepx_third_party` 的第一个参数一致。
已经拉取过的源码目录可以直接复用，例如 `build/_deps/glfw-src`。

## 新增一个依赖

1. 在 `CMakeLists.txt` 末尾追加一行：

```cmake
librepx_third_party(stb
    GITHUB  https://github.com/nothings/stb.git
    TAG     master
    TARGETS stb)
```

2. 若该仓库不提供 TARGETS 列出的目标，需要先在 CMakeLists 里自行 `add_library` 包装；
3. 在使用它的模块里 PRIVATE 链接，第三方头文件不要出现在 Public 头文件中；
4. 把版本、用途、许可证补进上面的表格。

## 约束

- 只允许商业友好许可证，MIT、BSD、Apache-2.0、zlib 可以，GPL 与 AGPL 一律不引入；
- 依赖必须固定在 tag 或 commit 上，不使用浮动分支，避免上游改动悄悄影响构建；
- 第三方类型不进入 librepx 的公开头文件，避免宏与命名冲突外溢到调用方；
- 第三方目标不加入安装导出集。bpx.visual 因此不参与 `cmake --install`，需要安装后再使用时，
  要先单独安装 GLFW 再修改导出规则。
