/**
 * @file BpxMeshStatus.h
 * @brief 单面/整件网格化结果状态
 */
#ifndef BPX_MESH_STATUS_H_INCLUDED
#define BPX_MESH_STATUS_H_INCLUDED

/// 单面网格化结果状态；调用方据此区分成功、空面与具体失败原因
enum class BpxMeshStatus
{
    Ok = 0,
    Empty,
    UnsupportedSurface,
    UntrimmedFallback,
    PlaneDeviation,
    OpenWire,
    DegenerateBoundary,
    SelfIntersection,
    TriangulationFailed,
    IndexError,
    /// 边采样在最大递归深度仍未满足弦高/转角容差
    SubdivisionLimit
};

/// 状态的稳定文本名（日志与测试断言使用）
const char* BpxMeshStatusName(BpxMeshStatus status) noexcept;

#endif  // BPX_MESH_STATUS_H_INCLUDED
