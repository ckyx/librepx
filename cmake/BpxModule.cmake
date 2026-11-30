#==============================================================================
# cmake/BpxModule.cmake
#
# 子模块构建的统一入口。每个子目录（Geometry / Topology ...）只声明一个
# librepx_add_module()，链接形态（STATIC / SHARED）由 LIBREPX_LINK_TYPE 统一
# 决定，也可在单个模块上用 LINK_TYPE 覆盖。
#==============================================================================
include_guard(GLOBAL)

include(${CMAKE_CURRENT_LIST_DIR}/BpxOutputDir.cmake)

#------------------------------------------------------------------------------
# librepx_enable_warnings(<target>)
#   编译告警策略：不做 -Werror（工业软件依赖链长，避免第三方头文件告警
#   阻塞构建），只提高告警等级并强制 UTF-8 源码编码。
#------------------------------------------------------------------------------
function(librepx_enable_warnings target)
    set(_warn_private)
    if(MSVC)
        list(APPEND _warn_private /W4 /permissive- /utf-8 /Zc:__cplusplus)
        list(APPEND _warn_private /wd4251)   # dll 接口上的 STL 成员告警（已知可接受）
    else()
        list(APPEND _warn_private -Wall -Wextra -Wpedantic)
        list(APPEND _warn_private -Wno-unknown-pragmas)
    endif()

    target_compile_options(${target} PRIVATE ${_warn_private})
endfunction()

#------------------------------------------------------------------------------
# librepx_add_module(<target>
#     ALIAS <alias>                       如 librepx::bpx
#     [OUTPUT_NAME <name>]                产物名，可含点，如 bpx.io
#     SOURCES <cpp>...                    必需
#     HEADERS <h>...                      必需（IDE 展示 + 安装清单）
#     PUBLIC_INCLUDE_DIRS <dir>...        构建树内的 Public 头文件目录
#     [PUBLIC_DEPS <target>...]           Public 依赖的其它模块目标
#     [LINK_TYPE STATIC|SHARED]           覆盖全局 LIBREPX_LINK_TYPE
#     [INSTALL]                           生成安装规则（默认跟随 LIBREPX_INSTALL）
#   )
#
# 输出（构建树）：
#   <target>            真实库目标（静态 .lib/.a 或 动态 .dll/.so）
#   <alias>             命名空间别名，供 target_link_libraries 使用
#
# 产物统一落在 LIBREPX_OUTPUT_DIR，默认工程根目录下的 bin。
#------------------------------------------------------------------------------
function(librepx_add_module target)
    cmake_parse_arguments(ARG
        "INSTALL"
        "ALIAS;LINK_TYPE;OUTPUT_NAME"
        "SOURCES;HEADERS;PUBLIC_INCLUDE_DIRS;PUBLIC_DEPS"
        ${ARGN})

    if(NOT ARG_SOURCES)
        message(FATAL_ERROR "librepx_add_module(${target}): SOURCES 不能为空")
    endif()
    if(NOT ARG_PUBLIC_INCLUDE_DIRS)
        message(FATAL_ERROR "librepx_add_module(${target}): 缺少 PUBLIC_INCLUDE_DIRS")
    endif()

    # ---- 链接形态：单模块覆盖优先，其次全局 LIBREPX_LINK_TYPE
    if(ARG_LINK_TYPE)
        string(TOUPPER "${ARG_LINK_TYPE}" _link_type)
    else()
        set(_link_type "${LIBREPX_LINK_TYPE_UPPER}")
    endif()
    if(NOT _link_type MATCHES "^(STATIC|SHARED)$")
        message(FATAL_ERROR
            "librepx_add_module(${target}): LINK_TYPE 只能是 STATIC 或 SHARED，当前为 '${_link_type}'")
    endif()

    add_library(${target} ${_link_type} ${ARG_SOURCES} ${ARG_HEADERS})

    if(ARG_ALIAS)
        add_library(${ARG_ALIAS} ALIAS ${target})
    endif()

    set_target_properties(${target} PROPERTIES
        CXX_STANDARD 17
        CXX_STANDARD_REQUIRED ON
        CXX_EXTENSIONS OFF
        POSITION_INDEPENDENT_CODE ON
        FOLDER "librepx/src")

    # ---- 产物名与输出目录：目标名可以带下划线，用户看到的库名按需带点
    if(ARG_OUTPUT_NAME)
        librepx_link_output_name(${target} "${ARG_OUTPUT_NAME}")
    endif()
    librepx_set_output_dir(${target})

    # ---- 动态库：版本号（Windows 下 VERSION 无实质意义，Linux/macOS 生效）
    if(_link_type STREQUAL "SHARED")
        set_target_properties(${target} PROPERTIES
            VERSION ${PROJECT_VERSION}
            SOVERSION ${PROJECT_VERSION_MAJOR})
        if(WIN32)
            # 头文件里没有 dllexport 宏，交给 CMake 自动导出全部符号。
            # 约束：仅函数与类静态成员/虚表可导出，全局数据变量不会被导出。
            set_target_properties(${target} PROPERTIES WINDOWS_EXPORT_ALL_SYMBOLS ON)
        endif()
        target_compile_definitions(${target} PRIVATE LIBREPX_SHARED_BUILD=1)
    else()
        target_compile_definitions(${target} PRIVATE LIBREPX_STATIC_BUILD=1)
    endif()

    # ---- 头文件目录：构建树用源目录（保持 flat include），安装树用 include/librepx
    #      逐条登记，避免多个目录被塞进同一个生成表达式后无法按接口剥离
    foreach(_public_dir IN LISTS ARG_PUBLIC_INCLUDE_DIRS)
        target_include_directories(${target} PUBLIC
            $<BUILD_INTERFACE:${_public_dir}>
            $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}/librepx>)
    endforeach()

    target_include_directories(${target} PRIVATE ${ARG_PUBLIC_INCLUDE_DIRS})

    if(ARG_PUBLIC_DEPS)
        target_link_libraries(${target} PUBLIC ${ARG_PUBLIC_DEPS})
    endif()

    target_compile_features(${target} PUBLIC cxx_std_17)

    librepx_enable_warnings(${target})

    # ---- 安装：库文件 + 扁平化头文件（与源码中 #include "Xxx.h" 的写法一致）
    if(ARG_INSTALL OR LIBREPX_INSTALL)
        install(TARGETS ${target}
            EXPORT librepxTargets
            RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
            LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
            ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
            INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/librepx)

        install(FILES ${ARG_HEADERS}
            DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/librepx)
    endif()
endfunction()
