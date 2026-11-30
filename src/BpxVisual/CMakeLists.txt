#==============================================================================
# src/BpxVisual —— 现代 OpenGL 线框可视化，产物名 bpx.visual
#
# 对外只暴露 Bpx 头文件，GLFW 与 OpenGL 一律 PRIVATE 链接，
# 因此 bpx.visual 不会把第三方依赖转嫁给调用方。
# 依赖核心库 bpx 读取拓扑，不反向被 bpx 引用。
#==============================================================================
if(NOT LIBREPX_WITH_GLVIEWER)
    return()
endif()

# 第三方目标不在导出集里，因此本库只做构建树内使用，暂不生成安装规则。
# 若要随包安装，需要同时把 GLFW 的安装目标纳入 librepxTargets。
set(_librepx_install_backup ${LIBREPX_INSTALL})
set(LIBREPX_INSTALL OFF)

librepx_module(BpxVisual
    TARGET bpx_visual
    ALIAS librepx::bpx_visual
    OUTPUT_NAME "bpx.visual"
    DEPS librepx::bpx)

set(LIBREPX_INSTALL ${_librepx_install_backup})

if(TARGET bpx_visual)
    # 第三方依赖只在本库内部使用：GLFW 提供窗口与上下文，OpenGL 提供驱动入口
    target_link_libraries(bpx_visual PRIVATE glfw ${LIBREPX_OPENGL_LINK_ITEM})
    message(STATUS "librepx: 可视化库 bpx.visual 已启用")
endif()
