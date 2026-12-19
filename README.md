# 3D Slicer

[![Continuous Integration](https://github.com/joaobalieiro/3d-slicer/actions/workflows/ci.yml/badge.svg?branch=develop)](https://github.com/joaobalieiro/3d-slicer/actions/workflows/ci.yml)

A modular C++20 desktop application for 3D printing preparation, focused on computational geometry, numerical methods, and automatic support generation through mathematical and topology optimization.

## Project status

Version **v0.2.0** marks the completion of Phase 1: mesh import and visualization. This is a development pre-release, not a production-ready slicer. The `main` branch contains published milestones; `develop` contains ongoing development.

The application is currently a single-model mesh viewer, not a production-ready slicer. Object manipulation, support generation, slicing, and printer-specific export are future milestones.

## Current features

- ASCII and binary STL import, with exact coordinate-based vertex indexing.
- Wavefront OBJ import, including positive and negative indices and triangulation of supported convex planar polygons.
- Interactive OpenGL 3.3 Core rendering with flat shading, depth testing, and back-face culling.
- Orbital camera rotation, pan, zoom, and automatic model framing.
- World-space Cartesian axes and a fixed XY reference grid.
- Model information panel with source filename, format, vertex and triangle counts, and dimensions in millimeters.
- Transactional model replacement: failed import or graphical preparation preserves the previous scene.
- Independent double-precision vector, matrix, quaternion, geometry, topology, and camera modules.
- Matrix transposition, inversion, point transformations, and affine direction transformations.
- Unit quaternion rotations, axis-angle construction, Euler angle conversion, and rotation composition.
- Independent object transformation module with pivot-based rotation, scaling, translation, and validated inverse matrices.
- Checked GPU attribute conversion and graphics API capacity validation, without arbitrary application-level limits on mesh complexity.
- Automated unit, regression, and integration tests managed through CTest.

## Architecture

| Module | Responsibility |
|---|---|
| `src/core/math` | Vector operations, homogeneous matrix transformations, matrix inversion, and unit quaternion rotations |
| `src/core/scene` | Object pose representation, pivot-based transformations, and validated transformation matrices |
| `src/core/geometry` | Indexed triangular meshes, primitives, geometric calculations, and topology analysis |
| `src/core/camera` | Independent orbital camera mathematics |
| `src/io` | STL and OBJ readers, common loading interface, and imported model metadata |
| `src/render` | CPU-side rendering data, GPU matrix conversion, OpenGL renderers, and shaders |
| `src/ui` | Qt Widgets interface, viewport, and model information panel |
| `src/app` | Application entry point |
| `tests` | Automated unit, regression, and integration tests |
| `docs` | Technical documentation |
| `.github/workflows` | Continuous integration |

The mathematical core and import modules do not depend on Qt or OpenGL. CPU-side rendering preparation can also be built and tested independently of the graphical application. Geometry is represented using double precision, with millimeter units and a right-handed, Z-up coordinate system. The original indexed geometry is retained independently of GPU resources.

See [Architecture and mathematical conventions](docs/architecture.md) for implementation details, limitations, numerical policies, and the technical audit.

## Download for Windows

Download the portable Windows x64 package from the [v0.2.0 pre-release](https://github.com/joaobalieiro/3d-slicer/releases/tag/v0.2.0). Extract the entire ZIP archive and launch `slicer.exe` from the extracted directory. Keep the accompanying DLLs and plugin directories in place.

Requirements: Windows x64, a driver supporting desktop OpenGL 3.3 Core or later, and the [Microsoft Visual C++ Redistributable x64](https://aka.ms/vc14/vc_redist.x64.exe). A separate Qt SDK installation is not required. The executable is unsigned.

SHA-256 of the corrected distribution archive:

```
6f69974cf60a67d2232324226e31a2d4deedf510122644fb5806789587e263b4
```

## Build requirements

- C++20-compatible compiler (MSVC 2022 on the primary development platform).
- CMake 3.28 or later.
- Ninja for the commands below.
- Qt 6.8.3 with Widgets, OpenGL, and OpenGLWidgets for graphical builds.
- A graphics driver supporting desktop OpenGL 3.3 Core or later for the graphical application.
- Git to clone the repository.

The primary graphical development environment is Windows x64 with Visual Studio Code and MSVC. Headless builds are also validated on Linux.

## Build from source on Windows

Open a terminal initialized for MSVC x64, such as the Visual Studio 2022 x64 Native Tools Command Prompt or a configured VS Code PowerShell terminal.

Clone the development branch:

```powershell
git clone --branch develop https://github.com/joaobalieiro/3d-slicer.git
cd 3d-slicer
```

Configure and build:

```powershell
cmake -S . -B build -G Ninja `
    -DCMAKE_BUILD_TYPE=Debug `
    -DSLICER_BUILD_GUI=ON `
    -DBUILD_TESTING=ON `
    -DCMAKE_PREFIX_PATH="C:/Qt/6.8.3/msvc2022_64"

cmake --build build
```

Adjust the Qt path to match the installed MSVC-compatible Qt kit. To launch the application, make its Qt runtime libraries available:

```powershell
$env:Path = "C:\Qt\6.8.3\msvc2022_64\bin;" + $env:Path
.\build\slicer.exe
```

## Using the application

Open **File > Open Model** or press **Ctrl+O**, then choose an STL or OBJ file. Successful import automatically frames the model and updates its information panel. Geometry is kept in its original coordinates and interpreted in millimeters.

| Input | Operation |
|---|---|
| Right mouse button drag | Orbital rotation |
| Middle mouse button drag | Camera pan |
| Mouse wheel | Zoom |
| F | Frame active model |
| Ctrl+O | Open model |
| Ctrl+Q | Exit |

The grid and axes are visual references, not a configurable printing platform. The camera controls navigate the scene; they do not transform the imported object.

## Testing

Run the tests from a configured graphical build:

```powershell
ctest --test-dir build --output-on-failure
```

For individual case output:

```powershell
ctest --test-dir build -V
```

### Headless build (without Qt)

The same commands work in a compatible C++ development terminal on Windows or Linux:

```sh
cmake -S . -B out/core -G Ninja -DCMAKE_BUILD_TYPE=Debug -DSLICER_BUILD_GUI=OFF -DBUILD_TESTING=ON
cmake --build out/core
ctest --test-dir out/core --output-on-failure
```

### Continuous integration

GitHub Actions runs the complete headless test suite on Windows (MSVC), Linux (GCC), and Linux (Clang with AddressSanitizer and UndefinedBehaviorSanitizer). The initial successful [CI run](https://github.com/joaobalieiro/3d-slicer/actions/runs/49144525373) passed all 13 CTest executables in each of the three environments. The current test inventory and numerical validation coverage are documented in the [testing strategy](docs/architecture.md#11-testing-strategy). Graphical validation, including context recreation, is performed manually in the Windows development environment; the CI does not exercise the Qt/OpenGL interface.

## Current limitations

- Single active model; no object placement, transformations, or support editing yet.
- OBJ support is a documented subset: triangles and supported convex planar polygons. Materials, texture rendering, and arbitrary concave polygon triangulation are not implemented.
- Import does not perform automatic mesh repair or guarantee printability.
- Geometry is converted to single precision for rendering; extreme coordinates can fail graphical validation or lose projection accuracy.
- Large meshes may cause long synchronous imports or exceed available memory or technical graphics buffer capacity. There are no arbitrary mesh-size restrictions, but arbitrarily large meshes are not guaranteed to render.
- The current renderer uses one vertex buffer per active mesh, and the current reference grid is fixed.
- Slicing, automatic support optimization, and printer-specific file export are not yet implemented.

## Development roadmap

- [x] Phase 0: Project foundation
- [x] Phase 1: Mesh import and visualization
- [ ] Phase 2: Object manipulation
- [ ] Phase 3: Manual support generation
- [ ] Phase 4: Geometric slicing
- [ ] Phase 5: Automatic support optimization
- [ ] Phase 6: Printer-specific export

Future research includes geometric intersection algorithms, mesh processing, support structure generation, discrete optimization, structural topology optimization, and numerical methods for additive manufacturing.

## Licensing

This project is licensed under the [MIT License](LICENSE).

Third-party dependencies remain subject to their respective licenses. The Windows package dynamically links to Qt 6.8.3, includes QtBase and QtSvg source archives, applicable license texts and third-party attribution files, and permits replacement of compatible Qt libraries. See [Qt 6.8 licensing](https://doc.qt.io/qt-6.8/licensing.html) and the package's `THIRD_PARTY_NOTICES.txt`.

## Author

João Pedro Pereira Balieiro  
Applied Mathematics and Scientific Computing — University of São Paulo (USP).
