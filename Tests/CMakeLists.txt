#==============================================================================
# Tests —— librepx 单元测试（GoogleTest + CTest）
#
# 依赖获取策略（优先级从高到低）：
#   1. LIBREPX_GTEST_SOURCE_DIR 指向本地 googletest 源码（离线环境）
#   2. find_package(GTest) 复用系统已安装的 GoogleTest
#   3. FetchContent 从 GitHub 拉取指定 tag（默认 v1.17.0）
#
# 动态库模式下测试 exe 与 bpx.dll、bpx.io.dll 同处 LIBREPX_OUTPUT_DIR，
# 直接可加载，无需配置 PATH，也不需要复制依赖。
#==============================================================================

# ------------------------------------------------------------------ GoogleTest
set(LIBREPX_GTEST_TAG "v1.17.0" CACHE STRING
    "FetchContent 拉取的 googletest 版本（git tag）")
set(LIBREPX_GTEST_SOURCE_DIR "" CACHE PATH
    "本地 googletest 源码目录；非空时直接 add_subdirectory，不联网")

if(LIBREPX_GTEST_SOURCE_DIR)
    if(NOT EXISTS ${LIBREPX_GTEST_SOURCE_DIR}/CMakeLists.txt)
        message(FATAL_ERROR
            "LIBREPX_GTEST_SOURCE_DIR='${LIBREPX_GTEST_SOURCE_DIR}' 不是有效的 googletest 源码目录")
    endif()
    set(_librepx_build_shared_saved ${BUILD_SHARED_LIBS})
    set(BUILD_SHARED_LIBS OFF)
    add_subdirectory(${LIBREPX_GTEST_SOURCE_DIR}
        ${CMAKE_CURRENT_BINARY_DIR}/googletest EXCLUDE_FROM_ALL)
    if(DEFINED _librepx_build_shared_saved)
        set(BUILD_SHARED_LIBS ${_librepx_build_shared_saved})
    endif()
    set(LIBREPX_GTEST_TARGET GTest::gtest)
    message(STATUS "librepx: 使用本地 googletest 源码 ${LIBREPX_GTEST_SOURCE_DIR}")
else()
    find_package(GTest QUIET)
    if(GTest_FOUND AND TARGET GTest::gtest)
        set(LIBREPX_GTEST_TARGET GTest::gtest)
        message(STATUS "librepx: 复用系统 GoogleTest")
    else()
        include(FetchContent)
        set(INSTALL_GTEST OFF CACHE BOOL "不安装 googletest" FORCE)

        # 测试只依赖静态 gtest：Windows 下 ctest 无需额外 PATH，避免 DLL 地狱
        set(_librepx_build_shared_saved ${BUILD_SHARED_LIBS})
        set(BUILD_SHARED_LIBS OFF)

        FetchContent_Declare(googletest
            GIT_REPOSITORY https://github.com/google/googletest.git
            GIT_TAG ${LIBREPX_GTEST_TAG}
            GIT_SHALLOW TRUE
            GIT_PROGRESS TRUE)

        FetchContent_MakeAvailable(googletest)

        if(DEFINED _librepx_build_shared_saved)
            set(BUILD_SHARED_LIBS ${_librepx_build_shared_saved})
        endif()

        set(LIBREPX_GTEST_TARGET GTest::gtest)
        message(STATUS "librepx: 已拉取 googletest ${LIBREPX_GTEST_TAG}")
    endif()
endif()

# ------------------------------------------------- 动态库运行期依赖自动搬运
# 所有产物默认落在同一个 LIBREPX_OUTPUT_DIR，测试 exe 与 bpx.dll、bpx.io.dll
# 同目录，加载时无需额外 PATH，也不必再复制 DLL。

# ---------------------------------------------------------------------- 用例
include(GoogleTest)

# 命名约定：Tests/<模块路径>/test_<被测类型>.cpp，目录按 src 的模块结构镜像，
# 文件名即 CTest 目标名。CONFIGURE_DEPENDS 让新增用例文件在下次 build 时自动登记。
file(GLOB_RECURSE LIBREPX_TEST_SOURCES CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/test_*.cpp)

if(NOT LIBREPX_TEST_SOURCES)
    message(WARNING "librepx: Tests/ 下没有找到 test_*.cpp，未注册任何单元测试")
endif()

foreach(_source IN LISTS LIBREPX_TEST_SOURCES)
    get_filename_component(_test "${_source}" NAME_WE)

    add_executable(${_test} ${_source})

    # 用例分散在 Tests/<模块>/ 下，公共夹具在 Tests/Support/Support.h，
    # 因此把 Tests/Support 加入包含路径，各子目录统一 #include "Support.h"。
    target_include_directories(${_test} PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/Support)

    # 测试数据目录：用例通过 LIBREPX_TEST_DATA_DIR 定位 Tests/Cad 下的样例
    target_compile_definitions(${_test} PRIVATE
        LIBREPX_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/Cad")

    # gtest_main 提供 main()，避免每个用例文件都要写入口函数
    target_link_libraries(${_test} PRIVATE
        GTest::gtest_main
        ${LIBREPX_GTEST_TARGET}
        librepx::librepx)

    # 可视化相关的用例额外链接 bpx.visual，并打开编译期开关
    if(_test MATCHES "BpxViewer|BpxVShape|BpxOrbitCamera|BpxMesh|BpxSTEP|BpxGlContext|BpxShaderProgram|BpxSurfaceTessellation|BpxMakeExtrusion" AND TARGET bpx_visual)
        target_link_libraries(${_test} PRIVATE librepx::bpx_visual)
        target_compile_definitions(${_test} PRIVATE LIBREPX_TEST_HAS_VISUAL=1)
    endif()

    set_target_properties(${_test} PROPERTIES
        CXX_STANDARD 17
        CXX_STANDARD_REQUIRED ON
        CXX_EXTENSIONS OFF
        FOLDER "librepx/tests")

    librepx_set_output_dir(${_test})

    # 测试目标不套用库的 /W4 策略：第三方 gtest 头文件告警不应污染构建日志
    if(MSVC)
        target_compile_options(${_test} PRIVATE /utf-8)
    else()
        target_compile_options(${_test} PRIVATE -Wall -Wextra)
    endif()

    # 先登记输出目录，再注册测试，保证发现阶段能加载同目录下的动态库
    gtest_discover_tests(${_test}
        DISCOVERY_MODE PRE_TEST
        DISCOVERY_TIMEOUT 30
        PROPERTIES
            TIMEOUT 30
            LABELS "unit")
endforeach()
