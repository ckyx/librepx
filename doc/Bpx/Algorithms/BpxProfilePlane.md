# BpxProfilePlane（平面轮廓分析）

- 头文件 `src/Bpx/Algorithms/BpxProfilePlaneAlgo.h/.cpp`
- 输入：`BpxShape`，必须是闭合 `Wire` 或 `Face`
- 输出：轮廓环列表或平面坐标系

## 接口

```cpp
struct BpxProfileLoops {
    const BpxTpWire* Outer;
    std::vector<const BpxTpWire*> Inner;
};

struct BpxProfilePlane {
    BpxPoint3d Origin;
    BpxVector3d Normal;
    BpxVector3d UDirection;
    BpxVector3d VDirection;
    double MaxDeviation;
};

BpxProfileLoops BpxProfilePlaneAlgo::ExtractLoops(
    const BpxShape& profile, double tolerance = 1e-7);

BpxProfilePlane BpxProfilePlaneAlgo::AnalyzePlanar(
    const BpxShape& profile, double tolerance = 1e-7);
```

## 规则

1. `Wire` 必须闭合；`Face` 返回外环与全部内环，内环也逐个检查闭合。
2. 每条边在 `[FirstParameter, LastParameter]` 上均匀采样 17 点（含两端）。
3. 以第一个采样点为原点，离原点最远的采样方向为 `U`；在单位方向空间里找最大张角
   确定法向，避免大坐标放大叉积量级。
4. 所有采样点到平面的距离不得超过 `tolerance`，否则抛 `std::invalid_argument`。
5. 返回的线框指针只读，生命周期由输入 `BpxShape` 保证。

## 使用方

`BpxMakeExtrusion` 用它取得外环/内环与平面坐标系；端盖用同一组 `U/V` 建
`BpxPlaneSurface`，顶面原点整体平移。

