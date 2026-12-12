add_executable(vector_tests
    test_vector.cpp
)

target_link_libraries(vector_tests PRIVATE
    slicer_core
)

add_test(
    NAME vector_tests
    COMMAND vector_tests
)