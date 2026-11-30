#==============================================================================
# cmake/BpxModuleDir.cmake
#
# 把一个源码目录自动登记为一个库目标：
#   - 收集该目录下全部 *.cpp / *.h（CONFIGURE_DEPENDS，新增文件无需改清单）
#   - 目录内暂无 .cpp 时跳过（占位目录不阻断构建）
#   - 链接形态、产物名、告警策略、安装规则全部交给 librepx_add_module()
#==============================================================================
include_guard(GLOBAL)

#------------------------------------------------------------------------------
# librepx_module(<目录名>
#     [TARGET <目标名>]           缺省为 librepx_<目录名小写>
#     [ALIAS <命名空间别名>]      如 librepx::bpx_io
#     [OUTPUT_NAME <产物名>]      可含点，如 bpx.io、bpx.visual
#     [LINK_TYPE STATIC|SHARED]   覆盖全局 LIBREPX_LINK_TYPE
#     [DEPS <public 依赖 target>...]
#   )
#------------------------------------------------------------------------------
function(librepx_module dir_name)
    cmake_parse_arguments(ARG "" "TARGET;ALIAS;OUTPUT_NAME;LINK_TYPE" "DEPS" ${ARGN})

    string(TOLOWER "${dir_name}" _lower)
    if(ARG_TARGET)
        set(_target "${ARG_TARGET}")
    else()
        set(_target "librepx_${_lower}")
    endif()
    set(_dir "${CMAKE_CURRENT_SOURCE_DIR}")

    file(GLOB _sources CONFIGURE_DEPENDS ${_dir}/*.cpp)
    file(GLOB _headers CONFIGURE_DEPENDS ${_dir}/*.h)

    # 头文件按扁平 include 方式对外暴露：模块根目录 + 一级子目录
    # （例如 BpxIo 的 Stl/、Step/、Bpx/），调用方无需写 "Stl/BpxSTLReader.h"。
    set(_include_dirs ${_dir})
    file(GLOB _child_dirs LIST_DIRECTORIES true ${_dir}/*)
    foreach(_child IN LISTS _child_dirs)
        if(IS_DIRECTORY ${_child} AND EXISTS ${_child})
            file(GLOB _child_headers CONFIGURE_DEPENDS ${_child}/*.h)
            if(_child_headers)
                list(APPEND _include_dirs ${_child})
            endif()
        endif()
    endforeach()

    if(NOT _sources)
        message(STATUS
            "librepx: ${dir_name} 目录暂无 .cpp，跳过构建（占位目录，新增源文件后重新 "
            "configure 即自动纳入）")
        return()
    endif()

    librepx_add_module(${_target}
        ALIAS "${ARG_ALIAS}"
        OUTPUT_NAME "${ARG_OUTPUT_NAME}"
        LINK_TYPE "${ARG_LINK_TYPE}"
        SOURCES ${_sources}
        HEADERS ${_headers}
        PUBLIC_INCLUDE_DIRS ${_include_dirs}
        PUBLIC_DEPS ${ARG_DEPS})
endfunction()
