#==============================================================================
# 3rdparty/CMakeLists.txt
#
# 外部依赖清单。当前只引入 OpenGL 相关依赖：
#   glfw    窗口与 OpenGL 上下文，同时提供 glfwGetProcAddress 用于加载现代 GL 入口
#   OpenGL  系统 OpenGL 库，由 find_package 查找，用于链接与运行期解析
#
# 新增依赖：在本文件末尾追加一行 librepx_third_party 调用，
# 再到对应模块的 CMakeLists 里 PRIVATE 链接目标即可。
#==============================================================================
include(${CMAKE_CURRENT_SOURCE_DIR}/../cmake/BpxThirdParty.cmake)

# ---- GLFW：关闭文档、示例、测试与安装，只保留库目标
set(GLFW_BUILD_DOCS     OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_TESTS    OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(GLFW_INSTALL        OFF CACHE BOOL "" FORCE)

librepx_third_party(glfw
    GITHUB  https://github.com/glfw/glfw.git
    TAG     3.4
    TARGETS glfw)

# ---- 系统 OpenGL：Windows 上是 opengl32，Linux 上是 GL 或 GLVND
#
# CMake 4.x 的 FindOpenGL 不一定生成 OpenGL::GL，而且导入目标默认只在当前目录可见，
# 跨子目录使用会出现目标找不到。这里统一折算成连接项字符串，交给链接阶段使用。
find_package(OpenGL REQUIRED)

if(WIN32)
    set(_librepx_opengl_item opengl32)
elseif(OPENGL_gl_LIBRARY)
    set(_librepx_opengl_item "${OPENGL_gl_LIBRARY}")
else()
    set(_librepx_opengl_item GL)
endif()

set(LIBREPX_OPENGL_LINK_ITEM "${_librepx_opengl_item}" CACHE INTERNAL "librepx 使用的 OpenGL 连接项")

message(STATUS "librepx 3rdparty: OpenGL 连接项 ${LIBREPX_OPENGL_LINK_ITEM}")
