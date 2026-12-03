#==============================================================================
# src —— 三个产物，两两之间单向依赖，谁都不反向依赖上游。
#
#   src/Bpx     数据结构与算法，合并为单库 bpx
#   src/BpxIo   文件交换，库名 bpx.io
#   src/Visual  现代 OpenGL 可视化，库名 bpx.visual，依赖 bpx
#
# 对外统一以 librepx::librepx 伞形目标暴露核心两库，可视化单独链接。
#==============================================================================

include(${CMAKE_CURRENT_SOURCE_DIR}/../cmake/BpxModuleDir.cmake)

# 核心库 bpx
add_subdirectory(Bpx)

# 交换库 bpx.io
add_subdirectory(BpxIo)

# 可视化库 bpx.visual
# 依赖 GLFW 与系统 OpenGL，受 LIBREPX_WITH_GLVIEWER 控制
if(LIBREPX_WITH_GLVIEWER AND EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/BpxVisual/CMakeLists.txt)
    add_subdirectory(BpxVisual)
endif()

# ---------------------------------------------------------------- 伞形目标
# 只聚合依赖，不产生额外产物，消费者只需
# target_link_libraries(x PRIVATE librepx::librepx)
add_library(librepx INTERFACE)
add_library(librepx::librepx ALIAS librepx)

set(_librepx_public_targets)
foreach(_alias librepx::bpx librepx::bpx_io)
    string(REPLACE "librepx::" "" _name "${_alias}")
    if(TARGET ${_name})
        list(APPEND _librepx_public_targets ${_alias})
    endif()
endforeach()

if(_librepx_public_targets)
    target_link_libraries(librepx INTERFACE ${_librepx_public_targets})
endif()

target_compile_features(librepx INTERFACE cxx_std_17)
set_target_properties(librepx PROPERTIES FOLDER "librepx")

# 示例程序（BpxDemo_*.cpp，每个文件一个可执行文件）
add_subdirectory(BpxExamples)

if(LIBREPX_INSTALL)
    install(TARGETS librepx EXPORT librepxTargets)
endif()
