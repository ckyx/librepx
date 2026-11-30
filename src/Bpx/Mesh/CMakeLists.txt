#==============================================================================
# Bpx.Mesh —— 增量细分与三角化
#==============================================================================
file(GLOB _bpx_mesh_sources CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/*.cpp)
file(GLOB _bpx_mesh_headers CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/*.h)

librepx_add_module(bpx_mesh
    ALIAS librepx::Bpx.Mesh
    OUTPUT_NAME "Bpx.Mesh"
    SOURCES ${_bpx_mesh_sources}
    HEADERS ${_bpx_mesh_headers}
    PUBLIC_INCLUDE_DIRS ${CMAKE_CURRENT_SOURCE_DIR}
    PUBLIC_DEPS librepx::Bpx.Topology)
