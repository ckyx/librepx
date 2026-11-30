#==============================================================================
# cmake/BpxThirdParty.cmake
#
# 外部依赖只在这里落地。每个依赖写一行 librepx_third_party 调用，
# 默认从 GitHub 拉取浅克隆，也可以用 LIBREPX_<依赖名>_SOURCE_DIR 指向本地源码，
# 便于内网与离线构建。
#==============================================================================
include_guard(GLOBAL)

include(FetchContent)

#------------------------------------------------------------------------------
# librepx_third_party(<name>
#     GITHUB <url>        仓库地址，只在联网模式下使用
#     TAG <git tag>       建议使用固定 tag，避免上游改动影响构建
#     [TARGETS <target>]  拉取后需要存在的目标，缺失即报错，防止接口漂移
#   )
#
# 本地源码优先：定义 LIBREPX_<NAME>_SOURCE_DIR 且路径存在时不联网
# <name> 建议全小写，与上游仓库目录名一致
#------------------------------------------------------------------------------
function(librepx_third_party name)
    cmake_parse_arguments(ARG "" "GITHUB;TAG" "TARGETS" ${ARGN})

    if(NOT ARG_GITHUB)
        message(FATAL_ERROR "librepx_third_party(${name}): 缺少 GITHUB 地址")
    endif()

    string(TOUPPER "${name}" _upper)
    set(_source_dir_var "LIBREPX_${_upper}_SOURCE_DIR")

    if(DEFINED ${_source_dir_var} AND EXISTS "${${_source_dir_var}}")
        message(STATUS "librepx 3rdparty: ${name} 使用本地源码 ${${_source_dir_var}}")
        FetchContent_Declare(${name} SOURCE_DIR "${${_source_dir_var}}")
    else()
        message(STATUS "librepx 3rdparty: ${name} 从 ${ARG_GITHUB} 拉取 ${ARG_TAG}")
        FetchContent_Declare(${name}
            GIT_REPOSITORY ${ARG_GITHUB}
            GIT_TAG        ${ARG_TAG}
            GIT_SHALLOW    TRUE
            GIT_PROGRESS   TRUE)
    endif()

    FetchContent_MakeAvailable(${name})

    foreach(_target IN LISTS ARG_TARGETS)
        if(NOT TARGET ${_target})
            message(FATAL_ERROR
                "librepx_third_party(${name}): 拉取完成但未生成目标 ${_target}")
        endif()
    endforeach()

    set(LIBREPX_3RDPARTY_${_upper}_AVAILABLE ON PARENT_SCOPE)
endfunction()
