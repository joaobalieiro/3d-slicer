add_library(slicer_core STATIC
    math/Vector.hpp
    math/Vector.cpp
)

target_include_directories(slicer_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)