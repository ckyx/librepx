#==============================================================================
# Bpx.Shape —— BpxShape 句柄、图、存储、索引
#==============================================================================
file(GLOB _bpx_shape_sources CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/*.cpp)
file(GLOB _bpx_shape_headers CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/*.h)

librepx_add_module(bpx_shape
    ALIAS librepx::Bpx.Shape
    OUTPUT_NAME "Bpx.Shape"
    SOURCES ${_bpx_shape_sources}
    HEADERS ${_bpx_shape_headers}
    PUBLIC_INCLUDE_DIRS ${CMAKE_CURRENT_SOURCE_DIR}
    PUBLIC_DEPS librepx::Bpx.Topology)
