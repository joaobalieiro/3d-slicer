cmake_minimum_required(VERSION 3.28)

project(
    Slicer3D
    VERSION 0.4.0
    LANGUAGES CXX
)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Generate compile_commands.json so VS Code IntelliSense can
# access the compiler flags and external library include paths.
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Allow the mathematical core and tests to run in environments
# without Qt, including future automated testing pipelines.
option(SLICER_BUILD_GUI "Build the graphical application" ON)

# Expose BUILD_TESTING before selecting optional application services.
include(CTest)

add_subdirectory(src/core)
add_subdirectory(src/io)
add_subdirectory(src/render)

# Import orchestration depends on both IO and CPU rendering data.
# Keep this dependency out of the mathematical core and file readers.
if(SLICER_BUILD_GUI OR BUILD_TESTING)
    find_package(Threads REQUIRED)
    add_library(slicer_import STATIC
        src/app/ModelImport.hpp
        src/app/ModelImport.cpp
    )
    target_include_directories(slicer_import PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/src
    )
    target_link_libraries(slicer_import PUBLIC
        slicer_io
        slicer_render_data
        Threads::Threads
    )
endif()

# Qt dependencies are restricted to graphical builds,
# preserving the independence of the mathematical core.
if(SLICER_BUILD_GUI)

    find_package(Qt6 REQUIRED COMPONENTS
        Widgets
        OpenGL
        OpenGLWidgets
    )

    add_executable(slicer
        src/app/main.cpp
        src/ui/MainWindow.hpp
        src/ui/MainWindow.cpp
        src/ui/ModelInformationPanel.hpp
        src/ui/ModelInformationPanel.cpp
        src/ui/TransformPanel.hpp
        src/ui/TransformPanel.cpp
        src/ui/SupportPanel.hpp
        src/ui/GizmoDrag.hpp
        src/ui/TransformGizmo.hpp
        src/ui/Viewport.hpp
        src/ui/Viewport.cpp
        src/render/Renderer.hpp
        src/render/Renderer.cpp
        src/render/ReferenceRenderer.hpp
        src/render/ReferenceRenderer.cpp
        src/render/PlatformRenderer.hpp
        src/render/PlatformRenderer.cpp
    )

    # Enable Qt meta-object generation for graphical state signals.
    set_target_properties(slicer PROPERTIES
        AUTOMOC ON
    )

    # Embed shader sources to avoid runtime filesystem dependencies.
    qt_add_resources(slicer "slicer_shaders"
        PREFIX "/shaders"
        BASE "${CMAKE_CURRENT_SOURCE_DIR}/src/render/shaders"
        FILES
            src/render/shaders/basic.vert
            src/render/shaders/basic.frag
            src/render/shaders/reference.vert
            src/render/shaders/reference.frag
            src/render/shaders/grid.vert
            src/render/shaders/grid.frag
    )

    target_include_directories(slicer PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
    )

    target_link_libraries(slicer PRIVATE
        Qt6::Widgets
        Qt6::OpenGL
        Qt6::OpenGLWidgets
        slicer_import
        slicer_core
        slicer_render_data
        slicer_io
    )

endif()

if(BUILD_TESTING)
    add_subdirectory(tests)
endif()