#==============================================================================
# src/BpxIo —— 文件交换库，产物名 bpx.io
#
# 负责 STEP AP203/AP214、STL 与自定义 BPX 格式的读写，与 bpx 之间是单向依赖：
# bpx.io 依赖 bpx，bpx 不引用任何交换代码。
#
# 源文件按交付形态分在 Stl/、Step/、Bpx/ 三个子目录，由本文件统一递归收集；
# 子目录里的 CMakeLists.txt 是拆分构建时期的遗留，不再参与构建，避免同一份
# .cpp 被登记两次。
#==============================================================================
file(GLOB_RECURSE _bpxio_sources CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/*.cpp)
file(GLOB_RECURSE _bpxio_headers CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/*.h)

# 扁平 include：根目录 + 各格式子目录（调用方直接 #include "BpxSTLReader.h"）
set(_bpxio_include_dirs ${CMAKE_CURRENT_SOURCE_DIR})
foreach(_fmt Stl Step Bpx)
    if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/${_fmt})
        list(APPEND _bpxio_include_dirs ${CMAKE_CURRENT_SOURCE_DIR}/${_fmt})
    endif()
endforeach()

librepx_add_module(bpx_io
    ALIAS librepx::bpx_io
    OUTPUT_NAME "bpx.io"
    SOURCES ${_bpxio_sources}
    HEADERS ${_bpxio_headers}
    PUBLIC_INCLUDE_DIRS ${_bpxio_include_dirs}
    PUBLIC_DEPS librepx::bpx)
