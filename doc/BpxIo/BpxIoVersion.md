# BpxIoVersion 交换模块版本入口

- 头文件 `src/BpxIo/BpxIoVersion.h`
- 所属库 `bpx_io`（产物 `bpx.io.lib` / `bpx.io.dll`）
- 模块 交换
- 测试 无独立用例（`test_BpxSTEP*` / `test_BpxBPX` / `test_BpxSTL` 覆盖同类交换路径）

## 职责

`bpx_io` 目前是**占位模块**：文件交换的真实实现在后续接入 STEP 读写时才补源文件，
但发布单位需要先立起来，否则库布局与安装导出无法定稿。`BpxIoVersion` 就是这个
入口，用来证明该目标可链接、可安装、有可调用的符号。

类本身是纯静态的，没有对象状态，也没有构造函数可调用。

## 接口

| 成员 | 返回 | 说明 |
| --- | --- | --- |
| `static const char* Name()` | `"bpx.io"` | 模块标识，固定值 |
| `static const char* Text()` | 形如 `"0.1.0"` | 版本号，取自工程版本 |

两个函数都在 `namespace BpxNsIo` 内声明，实现在 `BpxIoVersion.cpp`。

## 类型契约

| 维度 | 约定 |
| --- | --- |
| 值语义 | 无实例，仅静态函数 |
| 可变性 | 不可变，无状态 |
| 返回期限 | 返回指向静态存储的字符串字面量或等价常量，调用方不得释放 |
| 线程 | 无共享可变状态，可任意并发调用 |
| 异常 | 不抛异常 |

## 用法

```cpp
#include "BpxIoVersion.h"
#include <iostream>

int main()
{
    std::cout << librepx::BpxIoVersion::Name() << " "
              << librepx::BpxIoVersion::Text() << "\n";   // bpx.io 0.1.0
}
```

链接时使用别名 `librepx::bpx_io`；安装布局下产物名为 `lib/bpx.io.lib`。

## 演进方向

接入 STEP 读写时，新源文件挂在同一目标 `bpx_io` 里，`BpxIoVersion` 的语义不变，
只把 `Text()` 随工程版本一起推进。不另建库，避免出现「版本模块」与「实现模块」
两套发布单位。

## 相关类型

- 无。这是本模块唯一的公开类型。
- 版本约定的使用者：`README.md` 的产物表与安装导出集。
