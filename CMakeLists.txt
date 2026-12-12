cmake_minimum_required(VERSION 3.28)

project(
    Slicer3D
    VERSION 0.1.0
    LANGUAGES CXX
)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(SLICER_BUILD_GUI "Build the graphical application" ON)

# Mathematical core
add_subdirectory(src/core)

# Graphical application
if(SLICER_BUILD_GUI)

    find_package(Qt6 REQUIRED COMPONENTS Widgets)

    add_executable(slicer
        src/app/main.cpp
        src/ui/MainWindow.hpp
        src/ui/MainWindow.cpp
    )

    target_include_directories(slicer PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
    )

    target_link_libraries(slicer PRIVATE
        Qt6::Widgets
        slicer_core
    )

endif()

# Automated tests
include(CTest)

if(BUILD_TESTING)
    add_subdirectory(tests)
endif()