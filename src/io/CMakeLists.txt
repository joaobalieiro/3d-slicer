# Independent mesh import library.
# File readers must not depend on Qt or OpenGL.

add_library(slicer_io STATIC
    StlReader.hpp
    StlReader.cpp
    ObjReader.hpp
    ObjReader.cpp
    MeshLoader.hpp
    MeshLoader.cpp
    ImportedModel.hpp
    ImportedModel.cpp
)

target_include_directories(slicer_io PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/..
)

target_link_libraries(slicer_io PUBLIC
    slicer_core
)