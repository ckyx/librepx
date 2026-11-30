#==============================================================================
# Bpx.Algorithms —— 只读分析算法；代码文件统一以 Algo 结尾
#==============================================================================
file(GLOB _bpx_algorithms_sources CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/*.cpp)
file(GLOB _bpx_algorithms_headers CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/*.h)

librepx_add_module(bpx_algorithms
    ALIAS librepx::Bpx.Algorithms
    OUTPUT_NAME "Bpx.Algorithms"
    SOURCES ${_bpx_algorithms_sources}
    HEADERS ${_bpx_algorithms_headers}
    PUBLIC_INCLUDE_DIRS ${CMAKE_CURRENT_SOURCE_DIR}
    PUBLIC_DEPS librepx::Bpx.Shape)
