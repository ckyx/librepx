#==============================================================================
# BpxIo.Stl —— STL（ASCII / 二进制）网格读写
#==============================================================================
file(GLOB _bpxio_stl_sources CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/*.cpp)
file(GLOB _bpxio_stl_headers CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/*.h)

librepx_add_module(bpx_io_stl
    ALIAS librepx::BpxIo.Stl
    OUTPUT_NAME "BpxIo.Stl"
    SOURCES ${_bpxio_stl_sources}
    HEADERS ${_bpxio_stl_headers}
    PUBLIC_INCLUDE_DIRS ${CMAKE_CURRENT_SOURCE_DIR}
    PUBLIC_DEPS librepx::Bpx.Mesh librepx::Bpx.Shape)
