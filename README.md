# 3D Slicer

[![Continuous Integration](https://github.com/joaobalieiro/3d-slicer/actions/workflows/ci.yml/badge.svg?branch=develop)](https://github.com/joaobalieiro/3d-slicer/actions/workflows/ci.yml)

3D Slicer is a C++20 desktop application for preparing triangle meshes for 3D printing. You can inspect an STL or OBJ model, position it in millimeters and check its transformed geometry against a print volume. The long-term goal is automatic support generation through geometric analysis and topology optimization.

## Project status

| Version | What you can use |
|---|---|
| [Windows v0.4.0](#download-for-windows) | Phase 3 configurable plate, manual supports and cutaway inspection |
| [Windows v0.3.0](https://github.com/joaobalieiro/3d-slicer/releases/tag/v0.3.0) | Phase 2 object manipulation, placement and print-volume warnings |
| [Windows v0.2.0](https://github.com/joaobalieiro/3d-slicer/releases/tag/v0.2.0) | Phase 1 import and visualization |

This application prepares one model per session at a time. Automatic generation, layer slicing and printer export remain on the [roadmap](#development-roadmap).

## Current features

- Import ASCII or binary STL and Wavefront OBJ files in the background. Cancel a pending import or keep working with the current model until replacement succeeds.
- Inspect the original filename, format, vertex count, triangle count and dimensions in the **Information** tab.
- Orbit, pan, zoom and frame the model in a depth-tested OpenGL 3.3 Core viewport with world axes and a view-dependent XY grid. Apply session limits to display the light-gray platform and the build envelope.
- Select a visible triangle to edit the whole object. Move it in the XY plane, drag an axis or rotate around a ring.
- Enter absolute translations and angles in **Transformations**, center the surface in XY or place its lowest point at Z = 0.
- Undo and redo up to 100 object and support operations on one timeline. The indexed mesh stays in its original local coordinates.
- Define session-specific X, Y and Z limits. Warnings identify the violated boundaries while the object remains editable.

- Place orange supports on visible triangles, edit their feet, joints and tips and check them against the mesh, print limits and other supports.
- Inspect internal surfaces with an adjustable local cut plane. Hidden geometry still blocks a support.

## Architecture

| Module | Responsibility |
|---|---|
| `src/core/math` | Vector operations, homogeneous matrix transformations, matrix inversion, and unit quaternion rotations |
| `src/core/scene` | Poses, pivoted transforms, bounds, numeric edits, history, placement, support definitions and collision validation |
| `src/core/geometry` | Indexed meshes, primitives, geometric calculations, topology, face BVH and ray picking |
| `src/core/camera` | Independent orbital camera mathematics |
| `src/io` | STL and OBJ readers, common loading interface, and imported model metadata |
| `src/render` | CPU-side rendering data, GPU matrix conversion, OpenGL renderers, and shaders |
| `src/ui` | Qt main window, viewport, fixed tabbed sidebar and transformation gizmo |
| `src/app` | Application entry point and asynchronous CPU import coordinator |
| `tests` | Automated unit, regression, and integration tests |
| `docs` | Technical documentation |
| `.github/workflows` | Continuous integration |

The mathematical core and import modules do not depend on Qt or OpenGL. CPU-side rendering preparation can also be built and tested independently of the graphical application. Geometry is represented using double precision, with millimeter units and a right-handed, Z-up coordinate system. The original indexed geometry is retained independently of GPU resources.

See [Architecture and mathematical conventions](docs/architecture.md) for implementation details, limitations, numerical policies, and the technical audit.

## Download for Windows

### v0.4.0 — Manual supports and build platform

[Download the Windows x64 ZIP](https://github.com/joaobalieiro/3d-slicer/releases/download/v0.4.0/3d-slicer-v0.4.0-windows-x64.zip) · [SHA-256 file](https://github.com/joaobalieiro/3d-slicer/releases/download/v0.4.0/3d-slicer-v0.4.0-windows-x64.zip.sha256) · [Release notes](https://github.com/joaobalieiro/3d-slicer/releases/tag/v0.4.0)

Extract all files together and run `slicer.exe`. Open an STL or OBJ file, apply the print limits in **Transformations** and follow the [manual support guide](#place-and-edit-a-manual-support). Support edits last for the current session.

The unsigned build requires Windows x64, desktop OpenGL 3.3 Core or later and the [Microsoft Visual C++ Redistributable x64](https://aka.ms/vc14/vc_redist.x64.exe). It includes Qt 6.8.3. The [build revision](https://github.com/joaobalieiro/3d-slicer/commit/2103faf152a561b1cb1a6f22ccb892bafc7b45c6) is recorded in `BUILD.txt`. The SHA-256 below covers `3d-slicer-v0.4.0-windows-x64.zip`.

```
77cdc03391ee3430a2318f924898155671d987f9d64a4b4733f5176c63b97b70
```

### v0.3.0 — Object manipulation

[Download the Windows x64 ZIP](https://github.com/joaobalieiro/3d-slicer/releases/download/v0.3.0/3d-slicer-v0.3.0-windows-x64.zip) · [SHA-256 file](https://github.com/joaobalieiro/3d-slicer/releases/download/v0.3.0/3d-slicer-v0.3.0-windows-x64.zip.sha256) · [Release notes](https://github.com/joaobalieiro/3d-slicer/releases/tag/v0.3.0)

Extract the entire ZIP and start `slicer.exe` from the extracted directory. Keep the DLLs and plugin directories together. To try the controls, open an STL or OBJ file, select the surface and choose **Transformations**.

The unsigned application requires Windows x64, a driver supporting desktop OpenGL 3.3 Core or later and the [Microsoft Visual C++ Redistributable x64](https://aka.ms/vc14/vc_redist.x64.exe). The package includes the Qt 6.8.3 runtime.

The pre-release was built from [`663df89`](https://github.com/joaobalieiro/3d-slicer/commit/663df8944e54d7d3017a0eb2baf8ddc2f6555a53). The SHA-256 below applies to `3d-slicer-v0.3.0-windows-x64.zip`. GitHub also provides separate source archives.

```
f3370f7c54bf3f9a45db23ac96c419c013eb2b81aa303a5e057abc1ff348236b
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

Use a PowerShell terminal initialized for MSVC x64. The examples use Ninja and the Qt 6.8.3 MSVC kit.

Clone the development branch and enter its directory.

```powershell
git clone --branch develop https://github.com/joaobalieiro/3d-slicer.git
Set-Location 3d-slicer
```

Configure and build the application with tests enabled.

```powershell
cmake -S . -B build -G Ninja `
    -DCMAKE_BUILD_TYPE=Debug `
    -DSLICER_BUILD_GUI=ON `
    -DBUILD_TESTING=ON `
    -DCMAKE_PREFIX_PATH="C:/Qt/6.8.3/msvc2022_64"

cmake --build build
```

Use the same Qt kit for compilation and execution. Adjust both paths if your kit is installed elsewhere.

```powershell
$env:Path = "C:\Qt\6.8.3\msvc2022_64\bin;" + $env:Path
.\build\slicer.exe
```

## Using the application

### Open and place a model

1. Choose **File > Open Model** or press **Ctrl+O**. Select an STL or OBJ file. Coordinates are interpreted in millimeters. Opening another file replaces the active model only after preparation and GPU upload succeed.
2. Left-click the surface. An orange highlight and the gizmo indicate selection. Select **Transformations** in the fixed sidebar.
3. Enter translation in millimeters or rotation in degrees. Press **Apply** or **Enter**. Use **Discard edits** to reload the current pose before placement or reset.
4. Choose **Center XY** to align the center of the transformed surface bounds with the origin. Choose **Drop to Bed** to align the lowest surface vertex with Z = 0. Repeat this step after rotating if you need contact with the bed.
5. In **Print volume (mm)**, enter the full X and Y spans and the maximum Z height. Choose **Apply limits**. If a warning appears, reposition the model until it clears. **Clear limits** disables the check.

No printer dimensions are assumed. Clearing the limits keeps the grid and the stored support definitions. The **Information** tab continues to show the source dimensions after rotation or translation.

### Place and edit a manual support

1. Apply the print limits, position the part and open **Supports**. Shift-click a visible face. The anchor follows that original triangle when you move the model.
2. Adjust the radii, section dimensions and radial segments. Leave **Fixed base XY** unchecked to project the contact onto the bed. Enable it to enter an absolute foot position. The complete footprint must fit.
3. Enter a joint as three space-separated world coordinates per line in millimeters. Standard routes rise between tapers. **Spatial route** adds a vertical foot exit and an approach along the face normal. It permits horizontal and descending segments. **Suggest new route** samples possible detours and replaces the draft joints on success. Inspect the result before saving.
4. Choose **Preview**, then **Add support** or **Apply changes**. Select an existing support in the viewport or by ID. Move the foot in XY, a joint along a world axis, or the tip on the visible model. An invalid drag cannot replace the saved definition. Use **Cancel** to abandon a panel draft.
5. Use **Model cut (local)** and **Cut position** to inspect a cavity. The cut moves with the model. Both sides are visible during inspection. Back faces block selection through a wall and cannot receive a contact from the material side. Choose **Off** to restore the full view.

If a support disappears after rotation, check its ID in **Supports**. Correct the route, restore the pose or delete the definition. Replacing the part leaves old definitions marked as stale. Supports are session data. Save and export of a supported project are pending.

### Viewport controls

Click the viewport to give it keyboard focus. Object edits require a selection.

| Input | Action |
|---|---|
| Left-click a surface or empty space | Select the object or clear the selection |
| Left-drag the surface | Translate in a horizontal plane through the picked point |
| Left-drag a gizmo arrow or ring | Translate along or rotate around the chosen world axis |
| Esc during a drag | Cancel the preview and restore the committed pose |
| Left / Right, Down / Up, Page Down / Page Up | Move by −1 / +1 mm along X, Y or Z respectively |
| Shift with the same keys | Rotate by −5° / +5° around the corresponding world axis |
| Shift + left-click a visible front face | Start a support draft |
| Delete with a support selected | Remove that support |
| Ctrl+Z | Undo an object or support edit |
| Ctrl+Y or Ctrl+Shift+Z | Redo an object or support edit |
| Right-drag / middle-drag / wheel | Orbit / pan / zoom |
| F | Frame the active model |
| Ctrl+O / Ctrl+Q | Open a model / exit |

**Reset** restores the imported pose. A successful replacement clears selection, pending pose edits and the previous model's history. To abandon a pending import, use **Cancel import** in the status bar. Small files can finish before the button becomes visible.

## Testing

Run all 27 CTest executables from a configured graphical build.

```powershell
ctest --test-dir build --output-on-failure
```

Use verbose mode to inspect individual cases.

```powershell
ctest --test-dir build -V
```

### Headless build (without Qt)

Run the same suite without Qt in a compatible Windows or Linux development terminal.

```sh
cmake -S . -B out/core -G Ninja -DCMAKE_BUILD_TYPE=Debug -DSLICER_BUILD_GUI=OFF -DBUILD_TESTING=ON
cmake --build out/core
ctest --test-dir out/core --output-on-failure
```

### Continuous integration

The [Phase 3 audit workflow](https://github.com/joaobalieiro/3d-slicer/actions/runs/51956757143) passed on Windows with MSVC, Linux with GCC and Linux with Clang, AddressSanitizer and UndefinedBehaviorSanitizer at `f00351f`. These jobs run without the GUI. The Windows package underwent a separate [graphical check](docs/architecture.md#phase-3-windows-package).

The [Phase 3 baseline workflow](https://github.com/joaobalieiro/3d-slicer/actions/runs/51953094263) passed on Windows and Linux at `de3ae5a`. Its 912 CPU cases precede the audit changes. The [updated inventory](docs/architecture.md#11-testing-strategy) contains 923 cases in 27 executables. The [Phase 3 audit](docs/architecture.md#16-phase-3-technical-audit) distinguishes that workflow from local checks.

The [v0.3.0 build revision](https://github.com/joaobalieiro/3d-slicer/actions/runs/50674650525) passed 19/19 CTest executables on Windows with MSVC, Linux with GCC and Linux with Clang, AddressSanitizer and UndefinedBehaviorSanitizer. These executables contain [742 individual cases](docs/architecture.md#11-testing-strategy). The [Phase 2 audit](docs/architecture.md#15-phase-2-technical-audit) separates automated results from manual Qt and OpenGL checks.

## Current limitations

- One active model. Opening another file starts a replacement. Adding several parts to one plate is planned by Phase 5.
- OBJ supports triangles and a subset of convex planar polygons. Materials, textures and general concave triangulation are outside the current importer.
- Import preserves geometry without repairing meshes or certifying printability. The volume check measures containment only.
- The worker checks cancellation between processing stages. Parsing can take time to finish. GPU upload runs on the GUI thread and can cause a pause.
- Large inputs can exhaust memory or exceed single-buffer limits. Single-precision graphics can lose detail or reject extreme coordinates.
- A cut reveals the existing surface. It does not create a cap or determine material occupancy. The program does not yet fill layers, hollow parts, certify support printability or export printer jobs.

## Development roadmap

- [x] Phase 0 — Project foundation
- [x] Phase 1 — Mesh import and visualization
- [x] Phase 2 — Single-object manipulation, placement and print-volume checks (v0.3.0)
- [x] Phase 3 — Manual supports, collision checks and configurable plate (v0.4.0)
- [ ] Phase 4 — Geometric slicing
- [ ] Phase 5 — Automatic support optimization and [mixed STL/OBJ scenes](docs/architecture.md#multiple-models-by-phase-5) by this milestone
- [ ] Phase 6 — Printer-specific export

Future research includes geometric intersection algorithms, mesh processing, support structure generation, discrete optimization, structural topology optimization, and numerical methods for additive manufacturing.

## Licensing

This project is licensed under the [MIT License](LICENSE).

Third-party dependencies remain subject to their respective licenses. The Windows package dynamically links to Qt 6.8.3, includes QtBase and QtSvg source archives, applicable license texts and third-party attribution files, and permits replacement of compatible Qt libraries. See [Qt 6.8 licensing](https://doc.qt.io/qt-6.8/licensing.html) and the package's `THIRD_PARTY_NOTICES.txt`.

## Author

João Pedro Pereira Balieiro  
Applied Mathematics and Scientific Computing — University of São Paulo (USP).
