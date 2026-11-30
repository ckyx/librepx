#==============================================================================
# Bpx.Math —— 标量、点/向量、数值谓词
#==============================================================================
file(GLOB _bpx_math_sources CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/*.cpp)
file(GLOB _bpx_math_headers CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/*.h)

librepx_add_module(bpx_math
    ALIAS librepx::Bpx.Math
    OUTPUT_NAME "Bpx.Math"
    SOURCES ${_bpx_math_sources}
    HEADERS ${_bpx_math_headers}
    PUBLIC_INCLUDE_DIRS ${CMAKE_CURRENT_SOURCE_DIR})
