# BpxHandle

- 头文件 `src/Bpx/Foundation/BpxHandle.h`、`BpxRefCounted.h`
- 所属库 `bpx`
- 模块 公共基础
- 测试 `Tests/test_BpxHandle.cpp`

## 定位

`BpxHandle<T>` 是核心库**唯一的智能指针**：侵入式原子引用计数，句柄本身只有一个裸指针
大小。它统一了拓扑实体的所有权链（`Wire → CoEdge → Edge → Vertex/Curve`、
`Face → Surface/Wire`、`Shell → Face`、`Solid → Shell`、`Compound → Shape`），
使子图在父实体存活期间自动保活，不再依赖某个中央仓储是否还活着。

```text
BpxHandle<T>(ptr)                   // 接管，计数 +1（对象从 0 变 1）
BpxHandle<T>(ptr, BpxBorrowTag::Borrow)  // 借用，不计数、不负责销毁
BpxMakeHandle<T>(args...)           // 堆上构造并返回计数 1 的句柄
```

## 计数语义

| 操作 | 计数变化 |
| --- | --- |
| `BpxHandle<T>(new T(...))` | 0 → 1 |
| 拷贝构造 / 拷贝赋值 | +1 |
| 移动构造 / 移动赋值 | 不变，源句柄置空 |
| 析构 / `Reset()` | −1，减到 0 时对象通过 `BpxRefCounted::DecRef()` 自销毁 |
| `Release()` | 不变，句柄放弃引用并把裸指针交给调用方 |
| `UseCount()` | 只读诊断；空句柄返回 0 |

拓扑/曲面族的 `const T&` 重载用**借用句柄**实现：只登记指针、不参与计数，调用方必须
保证被引用对象比容器活得更久。测试夹具（栈对象或外部容器持有的对象）就走这条路径。

## 接口

| 成员 | 说明 |
| --- | --- |
| `Get()` | 底层指针，可为 `nullptr` |
| `operator->` / `operator*` | 空句柄调用是未定义行为 |
| `explicit operator bool()` / `IsNull()` | 判空 |
| `IsBorrowed()` | 是否借用句柄（不参与计数） |
| `Reset()` / `Release()` / `Swap()` | 释放 / 交出裸指针 / 交换 |
| `UseCount()` | 当前引用计数 |
| `DownCast<U>(handle)` | `dynamic_cast` 语义，失败返回空句柄 |
| `==` / `!=` / `<` / `std::hash` | 按底层对象地址比较/排序/哈希 |
| 派生 → 基类、非 const → const | 隐式句柄转换；反向或旁系必须 `DownCast` |

## 图令牌与身份

`BpxTpShape` 额外携带 `BpxGraphToken`。`BpxTpStorage` 构造时从进程级
`std::atomic<BpxGraphToken>` 领取唯一令牌，所有 `Create*` 实体都带上它；直接构造的
实体令牌为 0。`BpxTpShape::IsSame` 比较**类型 + 非零 Id + 图令牌**，因此不同图里
编号相同的实体不会互相相等，跨图组合则靠句柄保活。

## 使用约束

1. `T` 必须以 `BpxRefCounted` 为直接或间接基类，且对象分配在堆上。
2. 一个裸指针只应交给拥有句柄一次；重复包装会造成双重计数/双重销毁。
3. 空句柄解引用是未定义行为；解引用前用 `IsNull()` 或 `operator bool()` 判断。
4. 借用句柄不延长生命周期，典型用于栈上测试夹具与 `const T&` 重载。
5. `Release()` 不改变计数，调用方接管后必须自行 `DecRef()`。

## 与 OCC 的对应

| OCC | Bpx |
| --- | --- |
| `Standard_Transient` | `BpxRefCounted` |
| `Handle(T)` | `BpxHandle<T>` |
| `Handle::get()` / `IsNull()` / `DownCast()` | `Get()` / `IsNull()` / `DownCast<U>()` |
| 位置/方向随句柄 | 位置与方向仍留在实体自身（`BpxTpShape`） |

## 典型用法

```cpp
BpxHandle<BpxTpWire> wire = BpxMakeHandle<BpxTpWire>(1, token);  // 拥有
BpxHandle<BpxTpWire> borrowed(&stackWire, BpxBorrowTag::Borrow); // 借用

BpxHandle<BpxTpShape> base = wire;   // 派生 → 基类
if (!base.IsNull())
{
    base->Id();
}
```

形状（`BpxShape`）自身也是 `BpxRefCounted`：Maker 只持有 `BpxHandle<BpxShape> m_Shape`，
`Shape()` 返回副本，因此 Maker 析构后形状仍然有效。
