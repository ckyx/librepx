#==============================================================================
# BpxIo.Bpx —— 原生 .bpx 二进制读写
#==============================================================================
file(GLOB _bpxio_bpx_sources CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/*.cpp)
file(GLOB _bpxio_bpx_headers CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/*.h)

librepx_add_module(bpx_io_bpx
    ALIAS librepx::BpxIo.Bpx
    OUTPUT_NAME "BpxIo.Bpx"
    SOURCES ${_bpxio_bpx_sources}
    HEADERS ${_bpxio_bpx_headers}
    PUBLIC_INCLUDE_DIRS ${CMAKE_CURRENT_SOURCE_DIR}
    PUBLIC_DEPS librepx::Bpx.Shape)
