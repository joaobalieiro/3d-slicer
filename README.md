# 3D Slicer

A modular 3D printing slicer developed in C++20,
focused on computational geometry, mathematical
optimization and topology optimization.

## Project Overview

This project aims to develop a desktop application
for preparing three-dimensional models for additive
manufacturing.

Its long-term objective is to investigate automatic
support generation using computational geometry,
mathematical optimization and topology optimization.

The application is being developed incrementally,
with an independent mathematical core and a modular
graphical interface.

## Current Features

- Desktop application using Qt Widgets.
- Modular C++20 architecture.
- Independent mathematical core.
- Three-dimensional vector representation.
- Dot product implementation.
- Automated mathematical unit tests.
- Independent core compilation without Qt.

## Technologies

| Technology | Purpose |
|---|---|
| C++20 | Core development |
| CMake | Build configuration |
| Ninja | Build execution |
| MSVC | Windows C++ compiler |
| Qt 6 | Graphical interface |
| CTest | Automated testing |
| OpenGL | Future 3D rendering |
| Git and GitHub | Version control |

## Project Structure

```text
3d-slicer/
├── src/
│   ├── app/
│   │   └── main.cpp
│   ├── core/
│   │   ├── math/
│   │   │   ├── Vector.hpp
│   │   │   └── Vector.cpp
│   │   └── CMakeLists.txt
│   └── ui/
│       ├── MainWindow.hpp
│       └── MainWindow.cpp
├── tests/
│   ├── CMakeLists.txt
│   └── test_vector.cpp
├── docs/
│   └── architecture.md
├── CMakeLists.txt
├── .gitignore
└── README.md
```

For more information, see the
[architecture documentation](docs/architecture.md).

## Build Requirements

- C++20-compatible compiler.
- CMake 3.28 or later.
- Ninja.
- Qt 6.8.3 for the graphical application.

The current development environment uses Windows,
MSVC 2022 and Visual Studio Code.

## Installation

Clone the repository:

```powershell
git clone https://github.com/joaobalieiro/3d-slicer.git
cd 3d-slicer
```

## Building the Application

Initialize an MSVC x64 development environment.

Configure the project:

```powershell
cmake -S . -B build -G Ninja `
    -DCMAKE_BUILD_TYPE=Debug `
    -DSLICER_BUILD_GUI=ON `
    -DBUILD_TESTING=ON `
    -DCMAKE_PREFIX_PATH="C:/Qt/6.8.3/msvc2022_64"
```

Build the project:

```powershell
cmake --build build
```

Configure the Qt runtime path:

```powershell
$env:Path = "C:\Qt\6.8.3\msvc2022_64\bin;" + $env:Path
```

Run the application:

```powershell
.\build\slicer.exe
```

Adjust the Qt installation path if necessary.

## Running Tests

Execute the automated tests:

```powershell
ctest --test-dir build --output-on-failure
```

For detailed results:

```powershell
ctest --test-dir build -V
```

## Building Without Qt

The mathematical core and its tests can be compiled
independently of the graphical application.

```powershell
cmake -S . -B out/core -G Ninja `
    -DCMAKE_BUILD_TYPE=Debug `
    -DSLICER_BUILD_GUI=OFF `
    -DBUILD_TESTING=ON

cmake --build out/core

ctest --test-dir out/core --output-on-failure
```

## Development Roadmap

- [x] Phase 0: Project foundation
- [ ] Phase 1: Mesh import and visualization
- [ ] Phase 2: Object manipulation
- [ ] Phase 3: Manual support generation
- [ ] Phase 4: Geometric slicing
- [ ] Phase 5: Automatic support optimization
- [ ] Phase 6: Printer-specific export

## Research Directions

Future development will investigate:

- Computational geometry.
- Mesh processing.
- Geometric intersection algorithms.
- Support structure generation.
- Discrete optimization.
- Structural topology optimization.
- Numerical methods for additive manufacturing.

## Project Status

Current version: v0.1.0

Phase 0 — Project Foundation — completed.

The project currently provides a functional desktop
application foundation, an independent mathematical
core and automated unit tests.

The next development phase focuses on mesh import
and three-dimensional visualization using OpenGL.

This project is not yet intended for production printing.

## Author

João Pedro Pereira Balieiro

Applied Mathematics and Scientific Computing
- University of São Paulo (USP).