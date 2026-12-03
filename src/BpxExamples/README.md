# BpxExamples

可执行的用法示例：每个 `.cpp` 直接编成一个同名可执行文件，用来演示一条从「造形状」到「跑算法」的完整调用链，并打印可核对的结果。

## 命名方式

```
BpxDemo_<功能名>.cpp   →   可执行文件 BpxDemo_<功能名>.exe
```

- 前缀固定 `BpxDemo_`，后缀为 `.cpp`，中间是**功能名**，用大驼峰英文单词，不用空格/连字符/中文，例如 `BpxDemo_Fillet.cpp`、`BpxDemo_Chamfer.cpp`。
- 一个文件只演示一个功能；功能名与所演示的算法/建模器对应（`Fillet` ↔ `BpxMakeFillet`，`Chamfer` ↔ `BpxMakeChamfer`）。
- 新增文件不需要改 `CMakeLists.txt`：`file(GLOB BpxDemo_*.cpp)` 会自动把每个文件编成同名目标。
- 每个示例的 `main()` 返回 0 表示成功；失败时打印 `BpxStatusMessage()` 的状态并以非 0 退出。

## 当前示例

| 文件 | 可执行文件 | 内容 |
| --- | --- | --- |
| `BpxDemo_Fillet.cpp` | `BpxDemo_Fillet.exe` | 两块 10×10 平面面共一条直棱，`BpxMakeFillet` 做 R4 圆角，打印面数、过渡圆柱半径/轴、外环边数；结果写成 `BpxDemo_Fillet.stp` 并回读校验面数 |
| `BpxDemo_Chamfer.cpp` | `BpxDemo_Chamfer.exe` | 同样的棱，`BpxMakeChamfer` 做 3mm 等距倒角，打印面数、过渡平面法向、外环边数；结果写成 `BpxDemo_Chamfer.stp` 并回读校验面数 |
| `BpxDemo_Revolution.cpp` | `BpxDemo_Revolution.exe` | XZ 平面矩形绕 Z 轴转一整周（4 面、8 边、4 顶点，无端盖）与转 90°（6 面，含 2 张平面端盖），打印面数/曲面类别/边数/顶点数；整周结果写成 `BpxDemo_Revolution.stp` 并回读 |
| `BpxDemo_Sphere.cpp` | `BpxDemo_Sphere.exe` | `BpxMakeSphere` 解析球面：打印「1 面 + 1 边 + 2 极点」固定拓扑、旋转面轴向与母线半径、接缝 coedge 数、参数域网格三角形数；写成 `BpxDemo_Sphere.stp` 并在回读结果里确认 `BpxSphereSurface` |

## 构建与运行

```powershell
cmake -S . -B build -DLIBREPX_BUILD_TESTS=ON
cmake --build build --config Debug
cd bin\Debug
.\BpxDemo_Fillet.exe                  # 写 BpxDemo_Fillet.stp 到当前目录
.\BpxDemo_Fillet.exe out\fillet.stp   # 或显式指定输出路径（第一个参数）
```

示例把结果交给 `BpxSTEPWriter::WriteFile` 写 AP214 文本 STEP，再用 `BpxSTEPReader` 读回来核对面数，
读写不一致直接非 0 退出；文件里每张面是一个 `OPEN_SHELL` + `SHELL_BASED_SURFACE_MODEL`。

## 写法约定

- 只依赖对外伞形目标 `librepx::librepx`，不 include 私有实现文件。
- 输入形状用 `BpxMakePrimary` 自下而上拼（点 → 线框 → 面 → 复合体）：它继承 `BpxMakeShape`，每个对象自带图、按坐标复用点、按端点复用直线边，用 `Graph()` 把图传给下一个原语，示例里因此不出现 `BpxTpStorage`；圆角/倒角的棱直接 `BpxMakePrimary(graph, a, b).MakeAs<BpxEdge>()` 拿到，与两张面天然共享同一实体。再交给 Maker；不复制 `Tests/Support` 的夹具。
- 非库目标必须带 `/utf-8`（已配在 `CMakeLists.txt`），否则 MSVC 按 936 代码页解码中文注释会吞行、报莫名语法错误。
- 输出用 `std::printf` 纯 ASCII 文本，避免控制台编码问题。
