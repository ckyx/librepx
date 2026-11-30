#==============================================================================
# src/Bpx —— 数据结构与算法的归口目录，只产出一个库：bpx
#
# 子目录按职责拆分，彼此不建独立库目标，全部源文件合并进同一个 bpx
# 目标，因此对外只有 bpx.lib 或者 bpx.dll，不存在 geometry、topology
# 之类的中间库，调用方不会看到库之间的链接细节。
#
#   Foundation  公共基础件：Core / Handle / RefCounted
#   Math        标量、点/向量、二维多边形等数学值类型
#   Geometry    基础几何实体
#   Topology    纯拓扑实体：BpxTpShape / BpxTpVertex / … / BpxTpCompound
#   Shape       BpxShape 句柄 + BpxTpGraph + 存储 / 索引 / 校验
#   Modeling    建模器（构造即建图，Shape() 返回值句柄）
#   Mesh        细分与三角化
#   Algorithms  求交、离散化、重建（占位）
#
# 依赖方向：Foundation → Geometry → Topology → Shape → Modeling
# 目录内新增 .cpp/.h 由 CONFIGURE_DEPENDS 的 GLOB 自动纳入，无需改本文件。
# 新增一个子目录时，把目录名追加到 LIBREPX_BPX_SUBDIRS 即可。
#==============================================================================

set(LIBREPX_BPX_SUBDIRS
    Foundation
    Math
    Geometry
    Topology
    Shape
    Modeling
    Mesh
    Algorithms)

set(_bpx_sources)
set(_bpx_headers)
set(_bpx_include_dirs)

foreach(_sub IN LISTS LIBREPX_BPX_SUBDIRS)
    if(NOT IS_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/${_sub})
        continue()
    endif()

    file(GLOB _sub_sources CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/${_sub}/*.cpp)
    file(GLOB _sub_headers CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/${_sub}/*.h)

    list(APPEND _bpx_sources ${_sub_sources})
    list(APPEND _bpx_headers ${_sub_headers})
    list(APPEND _bpx_include_dirs ${CMAKE_CURRENT_SOURCE_DIR}/${_sub})
endforeach()

# 保留 include 目录顺序，让头文件按几何、拓扑的先后顺序被检索
list(REMOVE_DUPLICATES _bpx_include_dirs)

if(NOT _bpx_sources)
    message(FATAL_ERROR "src/Bpx 下没有任何 .cpp，无法生成 bpx 库")
endif()

librepx_add_module(bpx
    ALIAS librepx::bpx
    OUTPUT_NAME bpx
    SOURCES ${_bpx_sources}
    HEADERS ${_bpx_headers}
    PUBLIC_INCLUDE_DIRS ${_bpx_include_dirs})

list(LENGTH _bpx_sources _bpx_source_count)
message(STATUS "librepx: 核心库 bpx 已登记，源文件 ${_bpx_source_count} 个")
