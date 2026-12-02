#==============================================================================
# src/BpxTools/CMakeLists.txt
#
# 给人用的命令行程序（不是 CTest 用例）：参数驱动、跑完即退出，退出码表达结果。
#   Bpx_Viewer  读取 STEP / BPX 并显示，--headless 时只打印三角形数
#
# 与 Tests/ 的分工：
#   Tests/  → gtest 用例，由 ctest 发现并逐个登记（无需人工交互）
#   BpxTools/ → 可直接双击或带参数运行的 exe，不注册任何测试
#
# 位置与 src 下的库同级，但它不产出库，只是消费 bpx / bpx.io / bpx.visual 的宿主程序。
#==============================================================================

if(NOT TARGET librepx::bpx_io)
    message(WARNING "librepx: 缺少 bpx_io 模块，跳过 BpxTools（Bpx_Viewer 需要读写模块）")
    return()
endif()
if(NOT TARGET librepx::bpx_visual)
    message(WARNING "librepx: 缺少 bpx_visual 模块，跳过 BpxTools（Bpx_Viewer 需要查看器）")
    return()
endif()

add_executable(Bpx_Viewer Bpx_Viewer.cpp)

target_link_libraries(Bpx_Viewer PRIVATE
    librepx::librepx
    librepx::bpx_io
    librepx::bpx_visual)

# 编译期注入默认数据目录：exe 不靠当前工作目录猜文件位置
# （bin/Release 下常年堆着同名前缀的多个件，按 CWD 猜会静默换成别的模型）
target_compile_definitions(Bpx_Viewer PRIVATE
    LIBREPX_DATA_DIR="${CMAKE_SOURCE_DIR}/Tests/Cad"
    LIBREPX_DEFAULT_STEP="${CMAKE_SOURCE_DIR}/Tests/Cad/complex1.stp")

set_target_properties(Bpx_Viewer PROPERTIES
    CXX_STANDARD 17
    CXX_STANDARD_REQUIRED ON
    CXX_EXTENSIONS OFF
    FOLDER "librepx/tools")
librepx_set_output_dir(Bpx_Viewer)

if(MSVC)
    target_compile_options(Bpx_Viewer PRIVATE /utf-8)
else()
    target_compile_options(Bpx_Viewer PRIVATE -Wall -Wextra)
endif()
