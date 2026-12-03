# BpxMakePrimary

点、线、环、面、复合体的原语构造器。继承 `BpxMakeShape`，用 `MakeAs<T>()` 取具体类型，调用方不用碰 `BpxTpStorage`。

## 接口

```cpp
class BpxMakePrimary final : public BpxMakeShape
{
public:
    enum class Input { Empty, Point, Segment, Polyline, Curve, Wire, Shapes };

    // 图上下文
    BpxMakePrimary();                                         // 自带新图
    explicit BpxMakePrimary(double linearTolerance);           // 自带新图 + 容差
    explicit BpxMakePrimary(const BpxHandle<BpxTpGraph>& graph);        // 挂到已有图
    BpxMakePrimary(const BpxHandle<BpxTpGraph>& graph, double tol);

    // 点 -> BpxVertex
    explicit BpxMakePrimary(const BpxPoint3d& point);
    BpxMakePrimary(const BpxHandle<BpxTpGraph>& graph, const BpxPoint3d& point);

    // 两点 -> BpxEdge
    BpxMakePrimary(const BpxPoint3d& start, const BpxPoint3d& end);
    BpxMakePrimary(const BpxHandle<BpxTpGraph>& graph,
                   const BpxPoint3d& start, const BpxPoint3d& end);

    // 点列 -> 两点出 BpxEdge，三点及以上出 BpxWire
    explicit BpxMakePrimary(const std::vector<BpxPoint3d>& points,
                            bool closed = true);
    BpxMakePrimary(const BpxHandle<BpxTpGraph>& graph,
                   const std::vector<BpxPoint3d>& points, bool closed = true);

    // 曲线 + 参数区间 -> BpxEdge
    BpxMakePrimary(const BpxHandle<BpxCurve3d>& curve,
                   double firstParameter, double lastParameter);

    // 线框 -> BpxFace；不传平面时按线框绕向拟合
    explicit BpxMakePrimary(const BpxShape& wire);
    BpxMakePrimary(const BpxShape& wire,
                   const BpxHandle<BpxPlaneSurface>& plane);
    BpxMakePrimary(const BpxShape& wire, const BpxPoint3d& origin,
                   const BpxVector3d& u, const BpxVector3d& v);

    // 若干形状 -> BpxCompound
    explicit BpxMakePrimary(const std::vector<BpxShape>& shapes);

    const BpxHandle<BpxTpGraph>& Graph() const noexcept;
    double LinearTolerance() const noexcept;
    Input InputKind() const noexcept;

    template <typename HandleType>
    BpxResult<HandleType> MakeAs() const noexcept;   // BpxVertex/Edge/Wire/Face/Compound

    BpxResult<BpxShape> Make() const noexcept;       // 遮蔽基类，返回 BpxShape
    BpxShape Shape() const noexcept;
};
```

## 输入与产物的对应

| 输入 | 产物 | 典型写法 |
| --- | --- | --- |
| 一个点 | `BpxVertex` | `BpxMakePrimary(p).MakeAs<BpxVertex>()` |
| 两个点 | `BpxEdge` | `BpxMakePrimary(a, b).MakeAs<BpxEdge>()` |
| 三点及以上点列 | `BpxWire` | `BpxMakePrimary({p0,p1,p2,p3}).MakeAs<BpxWire>()` |
| 曲线 + 参数区间 | `BpxEdge` | `BpxMakePrimary(line, 0.0, 10.0).MakeAs<BpxEdge>()` |
| 线框（可带平面） | `BpxFace` | `BpxMakePrimary(wire, plane).MakeAs<BpxFace>()` |
| 若干形状 | `BpxCompound` | `BpxMakePrimary({faceA, faceB}).MakeAs<BpxCompound>()` |

请求的类型与输入不匹配时返回 `InvalidTopology`（例如对一条边要求 `BpxWire`），不会抛异常。

## 典型用法

```cpp
BpxMakePrimary wireA({p0, p1, p2, p3});                  // 第一条线框，自带一张图
BpxMakePrimary wireB(wireA.Graph(), {p0, p3, p4, p5});   // 同一张图，共用 p0、p3 和 p0→p3 棱

BpxWire wireAShape = wireA.MakeAs<BpxWire>().Value();

BpxMakePrimary faceA(wireAShape.Shape(), p0, uA, vA);     // 面
BpxFace face = faceA.MakeAs<BpxFace>().Value();

BpxMakePrimary shell({face.Shape(), otherFace.Shape()}); // 复合体
BpxCompound corner = shell.MakeAs<BpxCompound>().Value();

BpxMakePrimary edge(wireA.Graph(), p0, p3);              // 棱：复用的就是线框里那条边
BpxEdge shared = edge.MakeAs<BpxEdge>().Value();

BpxMakeFillet fillet(corner.Shape(), shared.Shape(), 4.0);
```

## 行为

- 每个构造器自带一张图（`Graph()`）；把它传给下一个构造器，所有原语就落在同一张图上。
- 同一张图内去重：坐标距离不超过容差的点复用同一个 `BpxTpVertex`，端点相同（正反均可）的直线边复用同一个 `BpxTpEdge`。这是两条线框能共用一条棱、圆角/倒角能定位到"两张面共享的棱"的前提。
- **不传 `Graph()` 就是各建一张图**：几何坐标相同，但顶点和边是互不相干的实体。两条线框不共用棱，两张面也装不进同一个复合体（`InvalidTopology`），圆角/倒角于是找不到"两张面共享的棱"而直接失败。只有单张面、单条线框这类不需要共享的输入才可以各建各的图。
- 结果缓存在构造器内：重复 `MakeAs` 返回同一个实体，不会重复建点建边。
- 面：给了平面就用给的，没给就按线框绕向拟合（Newell 法向），此时面法向就是绕向法向。
- 闭合点列末尾若与首点重合，自动去掉重复点再成环。
- 构造器本身不抛异常；点数不足、相邻点重合、跨图拼接这些在 `MakeAs` 时以状态返回。
  只有空图句柄、空线框（没有图可挂）才抛 `std::invalid_argument`。

## 限制

- 只建直线边与平面面；圆弧/圆柱面要传曲线句柄，或先用算法生成。
- 不跨图拼接：复合体成员必须同图，否则 `InvalidTopology`。
- 顶点去重是线性扫描，点数很多时退化为 O(n²)。

## 实现位置

`src/Bpx/Modeling/BpxMakePrimary.h/.cpp`。
