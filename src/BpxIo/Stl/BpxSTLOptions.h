/**
 * @file    BpxSTLOptions.h
 * @brief   STL 读写选项
 * @ingroup BpxIo
 *
 * @details
 *   STL 是纯三角面片格式：没有拓扑、没有单位、没有顶点共用（每个三角形自带
 *   三个顶点）。对应的口径：
 *   - 读：直接产出 `BpxMesh`（节点 + 三角形 + 节点法向），三角面法向默认参与
 *     着色；容器为空时返回 `BpxStatus::EmptyShape`。
 *   - 写：`BpxMesh` 直接写；给 `BpxShape` 时先用 `BpxIncrementalMesh` 网格化
 *     再写，容差与每边采样段数由本选项给出。
 */
#ifndef BPX_IO_STL_OPTIONS_H_INCLUDED
#define BPX_IO_STL_OPTIONS_H_INCLUDED

#include <cstddef>
#include <string>
#include "BpxNs.h"

namespace BpxNsIo
{

/// 文件形态；`Auto` 仅用于读，按字节数与头部一致性自动判定
enum class BpxSTLFormat
{
    Auto = 0,
    Ascii,
    Binary
};

struct BpxSTLReaderOptions
{
    /// 期望的文件形态；`Auto` 时先按“84 + 50 * n == 文件长度”判二进制
    BpxSTLFormat Format = BpxSTLFormat::Auto;

    /**
     * @brief 是否把文件里的 `facet normal` 当作节点法向
     *
     * 为 true 时每个三角形的三个节点共用这条面法向（平面着色）；
     * 面法向为零向量（很多导出器如此）时按三角形绕序补算。
     * 为 false 时 `Normals` 留空，下游按三角形几何法向平面着色。
     */
    bool UseFacetNormals = true;

    /// 顶点顺序是顺时针（外部约定）时置 true，读入后交换第二、三个顶点
    bool FlipFacets = false;

    /// 零面积三角形是否丢弃
    bool SkipDegenerate = true;

    /// 三角形数上限，0 表示不限制；超过即判定文件异常并拒绝读取
    std::size_t MaxTriangleCount = 0;
};

struct BpxSTLWriterOptions
{
    /// 默认写二进制（体积约为 ASCII 的三分之一）
    BpxSTLFormat Format = BpxSTLFormat::Binary;

    /// 写 ASCII 时的 `solid` 名，同时进二进制头部的 80 字节注释区
    std::string SolidName = "librepx";

    /// 由 `BpxShape` 写 STL 时的三角化弦高容差（mm），必须为正
    double LinearDeflection = 0.1;

    /// 由 `BpxShape` 写 STL 时每条边的采样段数，必须大于等于 1
    int SegmentsPerEdge = 16;

    /// 面法向缺失（网格没有节点法向）时是否按三角形绕序补算
    bool WriteFacetNormals = true;
};

}  // namespace BpxNsIo
#endif // BPX_IO_STL_OPTIONS_H_INCLUDED
