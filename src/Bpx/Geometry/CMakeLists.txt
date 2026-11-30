#==============================================================================
# Bpx.Geometry —— 曲线/曲面几何实体
#==============================================================================
file(GLOB _bpx_geometry_sources CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/*.cpp)
file(GLOB _bpx_geometry_headers CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/*.h)

librepx_add_module(bpx_geometry
    ALIAS librepx::Bpx.Geometry
    OUTPUT_NAME "Bpx.Geometry"
    SOURCES ${_bpx_geometry_sources}
    HEADERS ${_bpx_geometry_headers}
    PUBLIC_INCLUDE_DIRS ${CMAKE_CURRENT_SOURCE_DIR}
    PUBLIC_DEPS librepx::Bpx.Foundation librepx::Bpx.Math)
