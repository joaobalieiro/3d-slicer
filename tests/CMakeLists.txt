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

add_executable(matrix_tests
    test_matrix.cpp
)

target_link_libraries(matrix_tests PRIVATE
    slicer_core
)

add_test(
    NAME matrix_tests
    COMMAND matrix_tests
)

add_executable(quaternion_tests
    test_quaternion.cpp
)

target_link_libraries(quaternion_tests PRIVATE
    slicer_core
)

add_test(
    NAME quaternion_tests
    COMMAND quaternion_tests
)

add_executable(transform_tests
    test_transform.cpp
)

target_link_libraries(transform_tests PRIVATE
    slicer_core
)

add_test(
    NAME transform_tests
    COMMAND transform_tests
)

add_executable(object_state_tests
    test_object_state.cpp
)

target_link_libraries(object_state_tests PRIVATE
    slicer_core
)

add_test(
    NAME object_state_tests
    COMMAND object_state_tests
)

add_executable(build_plate_tests
    ImportTestSupport.hpp
    test_build_plate.cpp
)

target_link_libraries(build_plate_tests PRIVATE
    slicer_core
)

add_test(
    NAME build_plate_tests
    COMMAND build_plate_tests
)

add_executable(scene_state_tests
    ImportTestSupport.hpp
    test_scene_state.cpp
)

target_link_libraries(scene_state_tests PRIVATE
    slicer_core
)

add_test(
    NAME scene_state_tests
    COMMAND scene_state_tests
)

add_executable(support_anchor_tests
    ImportTestSupport.hpp
    test_support_anchor.cpp
)

target_link_libraries(support_anchor_tests PRIVATE
    slicer_core
)

add_test(
    NAME support_anchor_tests
    COMMAND support_anchor_tests
)

add_executable(support_base_tests
    ImportTestSupport.hpp
    test_support_base.cpp
)

target_link_libraries(support_base_tests PRIVATE
    slicer_core
)

add_test(
    NAME support_base_tests
    COMMAND support_base_tests
)

add_executable(support_body_tests
    ImportTestSupport.hpp
    test_support_body.cpp
)

target_link_libraries(support_body_tests PRIVATE
    slicer_core
)

add_test(
    NAME support_body_tests
    COMMAND support_body_tests
)

add_executable(support_collection_tests
    ImportTestSupport.hpp
    test_support_collection.cpp
)

target_link_libraries(support_collection_tests PRIVATE
    slicer_core
)

add_test(
    NAME support_collection_tests
    COMMAND support_collection_tests
)

add_executable(slice_scene_tests
    ImportTestSupport.hpp
    test_slice_scene.cpp
)

target_link_libraries(slice_scene_tests PRIVATE
    slicer_core
)

add_test(
    NAME slice_scene_tests
    COMMAND slice_scene_tests
)

add_executable(mesh_section_tests
    ImportTestSupport.hpp
    test_mesh_section.cpp
)

target_link_libraries(mesh_section_tests PRIVATE
    slicer_core
)

add_test(
    NAME mesh_section_tests
    COMMAND mesh_section_tests
)

add_executable(contours_tests
    ImportTestSupport.hpp
    test_contours.cpp
)

target_link_libraries(contours_tests PRIVATE
    slicer_core
)

add_test(
    NAME contours_tests
    COMMAND contours_tests
)

add_executable(regions_tests
    ImportTestSupport.hpp
    test_regions.cpp
)

target_link_libraries(regions_tests PRIVATE
    slicer_core
)

add_test(
    NAME regions_tests
    COMMAND regions_tests
)

add_executable(segment_relation_tests
    ImportTestSupport.hpp
    test_segment_relation.cpp
)

target_link_libraries(segment_relation_tests PRIVATE
    slicer_core
)

add_test(
    NAME segment_relation_tests
    COMMAND segment_relation_tests
)

add_executable(segment_cuts_tests
    ImportTestSupport.hpp
    test_segment_cuts.cpp
)

target_link_libraries(segment_cuts_tests PRIVATE
    slicer_core
)

add_test(
    NAME segment_cuts_tests
    COMMAND segment_cuts_tests
)

add_executable(planar_arrangement_tests
    ImportTestSupport.hpp
    test_planar_arrangement.cpp
)

target_link_libraries(planar_arrangement_tests PRIVATE
    slicer_core
)

add_test(
    NAME planar_arrangement_tests
    COMMAND planar_arrangement_tests
)

add_executable(boolean_regions_tests
    ImportTestSupport.hpp
    test_boolean_regions.cpp
)

target_link_libraries(boolean_regions_tests PRIVATE
    slicer_core
)

add_test(
    NAME boolean_regions_tests
    COMMAND boolean_regions_tests
)

add_executable(slice_layer_tests
    ImportTestSupport.hpp
    test_slice_layer.cpp
)

target_link_libraries(slice_layer_tests PRIVATE
    slicer_core
)

add_test(
    NAME slice_layer_tests
    COMMAND slice_layer_tests
)

add_executable(picking_tests
    test_picking.cpp
)

target_link_libraries(picking_tests PRIVATE
    slicer_core
)

add_test(
    NAME picking_tests
    COMMAND picking_tests
)

add_executable(mesh_primitives_tests
    test_mesh_primitives.cpp
)

target_link_libraries(mesh_primitives_tests PRIVATE
    slicer_core
)

add_test(
    NAME mesh_primitives_tests
    COMMAND mesh_primitives_tests
)

add_executable(render_mesh_tests
    test_render_mesh.cpp
)

target_link_libraries(render_mesh_tests PRIVATE
    slicer_render_data
)

add_test(
    NAME render_mesh_tests
    COMMAND render_mesh_tests
)

add_executable(stl_reader_tests
    test_stl_reader.cpp
)

target_link_libraries(stl_reader_tests PRIVATE
    slicer_io
    slicer_render_data
)

add_test(
    NAME stl_reader_tests
    COMMAND stl_reader_tests
)

add_executable(obj_reader_tests
    ImportTestSupport.hpp
    test_obj_reader.cpp
)

target_link_libraries(obj_reader_tests PRIVATE
    slicer_io
    slicer_render_data
)

add_test(
    NAME obj_reader_tests
    COMMAND obj_reader_tests
)

add_executable(mesh_loader_tests
    ImportTestSupport.hpp
    test_mesh_loader.cpp
)

target_link_libraries(mesh_loader_tests PRIVATE
    slicer_io
)

add_test(
    NAME mesh_loader_tests
    COMMAND mesh_loader_tests
)

add_executable(orbit_camera_tests
    test_orbit_camera.cpp
)

target_link_libraries(orbit_camera_tests PRIVATE
    slicer_core
)

add_test(
    NAME orbit_camera_tests
    COMMAND orbit_camera_tests
)

add_executable(reference_grid_tests
    test_reference_grid.cpp
)

target_link_libraries(reference_grid_tests PRIVATE
    slicer_render_data
)

add_test(
    NAME reference_grid_tests
    COMMAND reference_grid_tests
)

add_executable(grid_projection_tests
    ImportTestSupport.hpp
    test_grid_projection.cpp
)

target_link_libraries(grid_projection_tests PRIVATE
    slicer_render_data
)

add_test(
    NAME grid_projection_tests
    COMMAND grid_projection_tests
)

add_executable(reference_layout_tests
    ImportTestSupport.hpp
    test_reference_layout.cpp
)

target_link_libraries(reference_layout_tests PRIVATE
    slicer_render_data
)

add_test(
    NAME reference_layout_tests
    COMMAND reference_layout_tests
)

add_executable(imported_model_tests
    ImportTestSupport.hpp
    test_imported_model.cpp
)

target_link_libraries(imported_model_tests PRIVATE
    slicer_io
    slicer_render_data
)

add_test(
    NAME imported_model_tests
    COMMAND imported_model_tests
)

# Exercise the worker and screen-space calculations even with GUI disabled.
add_executable(model_import_tests
    ImportTestSupport.hpp
    test_model_import.cpp
)
target_link_libraries(model_import_tests PRIVATE slicer_import)
add_test(NAME model_import_tests COMMAND model_import_tests)
set_tests_properties(model_import_tests PROPERTIES TIMEOUT 60)

add_executable(gizmo_drag_tests test_gizmo_drag.cpp)
target_include_directories(gizmo_drag_tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
)
add_test(NAME gizmo_drag_tests COMMAND gizmo_drag_tests)