/**
 * @file    BpxSTLWriter.h
 * @brief   STL（ASCII / 二进制）写出器
 * @ingroup BpxIo
 *
 * @details
 *   两种入口：
 *   - 给 `BpxMesh`（Mesh 层结果，来自 `BpxIncrementalMesh`）——直接写面片；
 *   - 给 `BpxShape`——本类内部用 `BpxIncrementalMesh` 逐面网格化（容差与每边
 *     采样段数取 `BpxSTLWriterOptions`），再多面合并后写面片。
 *
 *   STL 不携带拓扑与单位，坐标按库内约定以毫米写出。
 */
#ifndef BPX_IO_STL_WRITER_H_INCLUDED
#define BPX_IO_STL_WRITER_H_INCLUDED

#include "BpxMesh.h"
#include "BpxResult.h"
#include "BpxSTLLog.h"
#include "BpxSTLOptions.h"

#include <string>
#include "BpxNs.h"

namespace BpxNsShape { class BpxShape; }
namespace BpxNsIo
{

class BpxSTLWriter final
{
public:
    explicit BpxSTLWriter(BpxSTLWriterOptions options = BpxSTLWriterOptions());

    /**
     * @brief 把网格写进 STL 文件
     * @param path 目标文件路径
     * @param mesh Mesh 层网格；没有三角形时返回 `BpxStatus::EmptyShape`
     */
    BpxResult<bool> WriteFile(const std::string& path, const BpxMesh& mesh);

    /**
     * @brief 把形状网格化后写进 STL 文件
     * @param path  目标文件路径
     * @param shape 任意拓扑实体（面/壳/实体/复合体均可）
     */
    BpxResult<bool> WriteFile(const std::string& path, const BpxShape& shape);

    /// 生成 STL 内容（二进制时为原始字节，ASCII 时为文本）
    BpxResult<std::string> WriteString(const BpxMesh& mesh);

    /// 网格化形状后生成 STL 内容
    BpxResult<std::string> WriteString(const BpxShape& shape);

    const BpxSTLLog& Log() const noexcept;
    const BpxSTLWriterOptions& Options() const noexcept;

    /**
     * @brief 按形状网格化并合并成一张三角网格（供写 STL 前复用/自检）
     * @param shape 任意拓扑实体
     * @param mesh  产出的网格（节点与三角形，法向留空走平面着色）
     * @return 是否至少产出一个三角形
     */
    bool BuildMesh(const BpxShape& shape, BpxMesh& mesh);

private:
    BpxResult<bool> WriteBytes(const std::string& path, const std::string& bytes);

    BpxSTLWriterOptions m_Options;
    BpxSTLLog m_Log;
};

}  // namespace BpxNsIo
#endif // BPX_IO_STL_WRITER_H_INCLUDED
