#==============================================================================
# Bpx.Foundation —— 公共基础件（RefCounted / Handle / Result）
#==============================================================================
file(GLOB _bpx_foundation_sources CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/*.cpp)
file(GLOB _bpx_foundation_headers CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/*.h)

librepx_add_module(bpx_foundation
    ALIAS librepx::Bpx.Foundation
    OUTPUT_NAME "Bpx.Foundation"
    SOURCES ${_bpx_foundation_sources}
    HEADERS ${_bpx_foundation_headers}
    PUBLIC_INCLUDE_DIRS ${CMAKE_CURRENT_SOURCE_DIR})
