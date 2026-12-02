#==============================================================================
# librepx —— 自包含 BREP 库（STEP AP203/AP214 解析，不依赖 OCCT）
#
# 目录职责：
#   src/Bpx     数据结构与算法，合并为单库 bpx
#   src/BpxIo   文件交换，库名 bpx.io，依赖 bpx
#   src/Visual  现代 OpenGL 可视化，库名 bpx.visual，依赖 bpx
#   Tests/      GoogleTest 单元测试 + CTest 集成
#
# 关键开关：
#   LIBREPX_LINK_TYPE = STATIC | SHARED   库的链接形态（默认 STATIC）
#   LIBREPX_BUILD_TESTS                   是否构建单元测试
#   LIBREPX_INSTALL                       是否生成安装/导出规则
#   LIBREPX_OUTPUT_DIR                    产物输出目录，默认工程根目录下 bin
#==============================================================================
cmake_minimum_required(VERSION 3.16...3.31)

project(librepx
    VERSION 0.1.0
    DESCRIPTION "Self-contained BREP topology library (no OCCT dependency)"
    LANGUAGES CXX)

# ---独立构建判定
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    set(LIBREPX_STANDALONE ON)
else()
    set(LIBREPX_STANDALONE OFF)
endif()

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

# 选项
set(LIBREPX_LINK_TYPE "STATIC" CACHE STRING
    "子模块库的链接形态：STATIC（静态库，默认）或 SHARED（动态库）")
set_property(CACHE LIBREPX_LINK_TYPE PROPERTY STRINGS STATIC SHARED)

string(TOUPPER "${LIBREPX_LINK_TYPE}" LIBREPX_LINK_TYPE_UPPER)
if(NOT LIBREPX_LINK_TYPE_UPPER MATCHES "^(STATIC|SHARED)$")
    message(FATAL_ERROR
        "LIBREPX_LINK_TYPE 只能取 STATIC 或 SHARED 当前值为 '${LIBREPX_LINK_TYPE}'")
endif()

option(LIBREPX_BUILD_TESTS "构建 librepx 单元测试" ${LIBREPX_STANDALONE})
option(LIBREPX_INSTALL "生成 install / export / find_package 规则" ${LIBREPX_STANDALONE})
option(LIBREPX_WITH_GLVIEWER "构建 OpenGL 可视化模块，需要联网拉取 GLFW 或提供本地源码" ${LIBREPX_STANDALONE})

if(LIBREPX_STANDALONE)
    if(NOT DEFINED CMAKE_CXX_STANDARD)
        set(CMAKE_CXX_STANDARD 17)
    endif()
    set(CMAKE_CXX_STANDARD_REQUIRED ON)
    set(CMAKE_CXX_EXTENSIONS OFF)
endif()

# 子模块构建工具
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/BpxOutputDir.cmake)
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/BpxModule.cmake)

# 外部依赖
# GLViewer 需要 GLFW 与系统 OpenGL，统一在 3rdparty 目录落地
if(LIBREPX_WITH_GLVIEWER)
    add_subdirectory(3rdparty)
endif()

# 源码
add_subdirectory(src)

# 测试
# 可视化用例写在 Tests 里，与其余用例共用一套 ctest 流程，不再单独维护 examples
if(LIBREPX_BUILD_TESTS)
    enable_testing()
    add_subdirectory(Tests)
endif()
if(LIBREPX_BUILD_TOOLS)
    add_subdirectory(src/BpxTools)
endif()

# 安装 / 导出 / 打包
if(LIBREPX_INSTALL)
    set(LIBREPX_CMAKE_INSTALL_DIR ${CMAKE_INSTALL_LIBDIR}/cmake/librepx)

    install(EXPORT librepxTargets
        NAMESPACE librepx::
        FILE librepxTargets.cmake
        DESTINATION ${LIBREPX_CMAKE_INSTALL_DIR})

    configure_package_config_file(
        ${CMAKE_CURRENT_SOURCE_DIR}/cmake/BpxConfig.cmake.in
        ${CMAKE_CURRENT_BINARY_DIR}/librepxConfig.cmake
        INSTALL_DESTINATION ${LIBREPX_CMAKE_INSTALL_DIR})

    write_basic_package_version_file(
        ${CMAKE_CURRENT_BINARY_DIR}/librepxConfigVersion.cmake
        VERSION ${PROJECT_VERSION}
        COMPATIBILITY SameMajorVersion)

    install(FILES
        ${CMAKE_CURRENT_BINARY_DIR}/librepxConfig.cmake
        ${CMAKE_CURRENT_BINARY_DIR}/librepxConfigVersion.cmake
        DESTINATION ${LIBREPX_CMAKE_INSTALL_DIR})

    # 构建树内直接 consume
    export(EXPORT librepxTargets
        NAMESPACE librepx::
        FILE ${CMAKE_CURRENT_BINARY_DIR}/librepxTargets.cmake)
endif()
