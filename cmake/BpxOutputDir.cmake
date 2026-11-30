#==============================================================================
# cmake/BpxOutputDir.cmake
#
# 统一输出目录。所有库与可执行文件的产物集中到 LIBREPX_OUTPUT_DIR，
# 默认是工程根目录下的 bin，便于直接双击运行示例或取走二进制。
#
# 多配置生成器（Visual Studio）下，Debug 与 Release 的 obj 各自独立，但产物名
# 相同；若把两种配置的 .lib 都钉在同一条路径，后一次构建会覆盖前一次的库，
# 而 MSBuild 的增量检查只比对 obj 时间戳，不会发现库其实是另一种配置的，
# 于是链接期报 LNK2038（_ITERATOR_DEBUG_LEVEL / RuntimeLibrary 不匹配）。
# 因此产物按 $<CONFIG> 再分一层：bin/Debug、bin/Release 互不覆盖。
# 想要扁平结构可把 LIBREPX_OUTPUT_DIR 改成其它路径，但没有配置隔离时会重现
# 上述覆盖问题。
#==============================================================================
include_guard(GLOBAL)

if(NOT DEFINED LIBREPX_OUTPUT_DIR)
    if(LIBREPX_STANDALONE)
        set(_librepx_default_out ${CMAKE_SOURCE_DIR}/bin)
    else()
        set(_librepx_default_out ${CMAKE_BINARY_DIR}/bin)
    endif()
    set(LIBREPX_OUTPUT_DIR "${_librepx_default_out}" CACHE PATH
        "库与可执行文件的统一输出目录（其下按配置再分 Debug / Release）")
endif()

file(MAKE_DIRECTORY ${LIBREPX_OUTPUT_DIR})

#------------------------------------------------------------------------------
# librepx_set_output_dir(<target>)
#   把目标的三类产物与调试符号都指到 LIBREPX_OUTPUT_DIR/$<CONFIG>。
#   ARCHIVE 静态库与导入库，LIBRARY 动态库，RUNTIME 可执行文件。
#   $<CONFIG> 让两种配置彻底分离，避免库被另一配置覆盖后链接失败。
#------------------------------------------------------------------------------
function(librepx_set_output_dir target)
    set(_out "${LIBREPX_OUTPUT_DIR}/$<CONFIG>")

    foreach(_cfg "" _DEBUG _RELEASE _RELWITHDEBINFO _MINSIZEREL)
        set_target_properties(${target} PROPERTIES
            ARCHIVE_OUTPUT_DIRECTORY${_cfg} ${_out}
            LIBRARY_OUTPUT_DIRECTORY${_cfg} ${_out}
            RUNTIME_OUTPUT_DIRECTORY${_cfg} ${_out}
            PDB_OUTPUT_DIRECTORY${_cfg} ${_out})
    endforeach()
endfunction()

#------------------------------------------------------------------------------
# librepx_link_output_name(<target> <name>)
#   CMake 目标名不能带点，而用户可见的产物名需要 bpx、bpx.io、bpx.visual
#   这种形态，因此输出名与目标名分开设置。
#------------------------------------------------------------------------------
function(librepx_link_output_name target name)
    set_target_properties(${target} PROPERTIES OUTPUT_NAME "${name}")
endfunction()
