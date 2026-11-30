#==============================================================================
# BpxIo.Step —— STEP AP203/AP214 读写
#==============================================================================
file(GLOB _bpxio_step_sources CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/*.cpp)
file(GLOB _bpxio_step_headers CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/*.h)

librepx_add_module(bpx_io_step
    ALIAS librepx::BpxIo.Step
    OUTPUT_NAME "BpxIo.Step"
    SOURCES ${_bpxio_step_sources}
    HEADERS ${_bpxio_step_headers}
    PUBLIC_INCLUDE_DIRS ${CMAKE_CURRENT_SOURCE_DIR}
    PUBLIC_DEPS librepx::Bpx.Shape librepx::Bpx.Geometry)
