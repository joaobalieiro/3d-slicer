cmake_minimum_required(VERSION 3.28)

project(
    Slicer3D
    VERSION 0.1.0
    LANGUAGES CXX
)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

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
)