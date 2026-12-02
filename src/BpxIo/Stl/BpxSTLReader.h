/**
 * @file    BpxSTLReader.h
 * @brief   STL（ASCII / 二进制）读取器
 * @ingroup BpxIo
 *
 * @details
 *   STL 只有三角面片，没有拓扑，所以读出的结果是 Mesh 层的 `BpxMesh`：
 *   - `Nodes()`：每个三角形自带三个节点（不做位置去重，STL 本身不共享顶点）；
 *   - `Triangles()`：按文件顺序的下标三角形；
 *   - `Normals()`：`UseFacetNormals` 为 true 时按 `facet normal` 写入（与节点等长）。
 *
 *   文件形态默认自动判定，判据见 `BpxSTLFormat`。
 */
#ifndef BPX_IO_STL_READER_H_INCLUDED
#define BPX_IO_STL_READER_H_INCLUDED

#include "BpxMesh.h"
#include "BpxResult.h"
#include "BpxSTLLog.h"
#include "BpxSTLOptions.h"

#include <string>
#include "BpxNs.h"

namespace BpxNsIo
{

class BpxSTLReader final
{
public:
    explicit BpxSTLReader(BpxSTLReaderOptions options = BpxSTLReaderOptions());

    /**
     * @brief 读 STL 文件
     * @param path 文件路径（不按当前工作目录猜路径）
     * @return 三角形网格；文件打不开为 `NotFound`，内容非法为 `InvalidInput`，
     *         没有任何三角形为 `EmptyShape`
     */
    BpxResult<BpxMesh> ReadFile(const std::string& path);

    /**
     * @brief 从内存内容读 STL（ASCII 文本或二进制块均可）
     * @param bytes 文件原始字节
     */
    BpxResult<BpxMesh> ReadString(const std::string& bytes);

    const BpxSTLLog& Log() const noexcept;
    const BpxSTLReaderOptions& Options() const noexcept;

    /// 按字节数与头部三角数判断文件形态
    static BpxSTLFormat DetectFormat(const std::string& bytes);

private:
    BpxResult<BpxMesh> ReadBinary(const std::string& bytes);
    BpxResult<BpxMesh> ReadAscii(const std::string& bytes);

    BpxSTLReaderOptions m_Options;
    BpxSTLLog m_Log;
};

}  // namespace BpxNsIo
#endif // BPX_IO_STL_READER_H_INCLUDED
