#==============================================================================
# BpxExamples —— 可执行示例；每个 BpxDemo_*.cpp 编成一个同名可执行文件
#
# 只依赖对外伞形目标 librepx::librepx（核心库，不含可视化）。
# 示例源文件带中文注释，必须和库一样按 UTF-8 读源码（否则 MSVC 按 936 代码页
# 解码会吃掉行尾、报莫名其妙的语法错误）。
#==============================================================================

file(GLOB _bpx_demo_sources CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/BpxDemo_*.cpp)

foreach(_demo_source ${_bpx_demo_sources})
    get_filename_component(_demo_name ${_demo_source} NAME_WE)

    add_executable(${_demo_name} ${_demo_source})
    target_link_libraries(${_demo_name} PRIVATE librepx::librepx)
    target_compile_features(${_demo_name} PRIVATE cxx_std_17)

    if(MSVC)
        target_compile_options(${_demo_name} PRIVATE
            /utf-8 /permissive- /W4 /Zc:__cplusplus)
    else()
        target_compile_options(${_demo_name} PRIVATE -Wall -Wextra)
    endif()

    librepx_set_output_dir(${_demo_name})
    set_target_properties(${_demo_name} PROPERTIES FOLDER "librepx/examples")
endforeach()
