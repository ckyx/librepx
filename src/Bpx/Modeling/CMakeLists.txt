#==============================================================================
# Bpx.Modeling —— 建模器；拉伸算法在 Bpx.Algorithms 中单独实现
#==============================================================================
file(GLOB _bpx_modeling_sources CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/*.cpp)
file(GLOB _bpx_modeling_headers CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/*.h)

librepx_add_module(bpx_modeling
    ALIAS librepx::Bpx.Modeling
    OUTPUT_NAME "Bpx.Modeling"
    SOURCES ${_bpx_modeling_sources}
    HEADERS ${_bpx_modeling_headers}
    PUBLIC_INCLUDE_DIRS ${CMAKE_CURRENT_SOURCE_DIR}
    PUBLIC_DEPS
        librepx::Bpx.Shape
        librepx::Bpx.Algorithms)
