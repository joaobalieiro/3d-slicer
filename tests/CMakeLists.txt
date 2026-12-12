add_executable(vector_tests
    test_vector.cpp
)

# Link the production mathematical implementation instead of
# duplicating its source code in the test executable.
target_link_libraries(vector_tests PRIVATE
    slicer_core
)

# CTest determines the test status from the executable's exit code.
add_test(
    NAME vector_tests
    COMMAND vector_tests
)

add_executable(mesh_tests
    test_mesh.cpp
)

target_link_libraries(mesh_tests PRIVATE
    slicer_core
)

add_test(
    NAME mesh_tests
    COMMAND mesh_tests
)

add_executable(mesh_geometry_tests
    test_mesh_geometry.cpp
)

target_link_libraries(mesh_geometry_tests PRIVATE
    slicer_core
)

add_test(
    NAME mesh_geometry_tests
    COMMAND mesh_geometry_tests
)

add_executable(mesh_topology_tests
    test_mesh_topology.cpp
)

target_link_libraries(mesh_topology_tests PRIVATE
    slicer_core
)

add_test(
    NAME mesh_topology_tests
    COMMAND mesh_topology_tests
)