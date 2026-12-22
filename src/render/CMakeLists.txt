# CPU-side rendering data preparation.
# Independent of Qt and OpenGL.

add_library(slicer_render_data STATIC
    GpuMatrix.hpp
    SceneMatrices.hpp
    RenderMesh.hpp
    RenderMesh.cpp
    ReferenceGrid.hpp
    ReferenceGrid.cpp
    GridProjection.hpp
    GridProjection.cpp
    ReferenceLayout.hpp
    ReferenceLayout.cpp
    PlatformFrame.hpp
)

target_include_directories(slicer_render_data PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/..
)

target_link_libraries(slicer_render_data PUBLIC
    slicer_core
)