#==============================================================================
# Bpx.Topology —— 纯拓扑实体
#==============================================================================
file(GLOB _bpx_topology_sources CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/*.cpp)
file(GLOB _bpx_topology_headers CONFIGURE_DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/*.h)

librepx_add_module(bpx_topology
    ALIAS librepx::Bpx.Topology
    OUTPUT_NAME "Bpx.Topology"
    SOURCES ${_bpx_topology_sources}
    HEADERS ${_bpx_topology_headers}
    PUBLIC_INCLUDE_DIRS ${CMAKE_CURRENT_SOURCE_DIR}
    PUBLIC_DEPS
        librepx::Bpx.Foundation
        librepx::Bpx.Math
        librepx::Bpx.Geometry)
