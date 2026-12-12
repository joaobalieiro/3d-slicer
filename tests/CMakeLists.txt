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