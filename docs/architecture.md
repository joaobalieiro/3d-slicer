# Software Architecture

## 1. Overview

The project is a modular 3D printing slicer developed
in C++20, with an emphasis on computational geometry,
mathematical optimization and topology optimization.

The graphical interface and mathematical core are
designed as independent components.

## 2. Current Modules

| Module | Responsibility |
|---|---|
| app | Application initialization and lifecycle |
| core | Independent domain logic |
| core/math | Mathematical and geometric operations |
| ui | Graphical user interface |
| tests | Automated tests |
| docs | Technical documentation |

## 3. Future Modules

| Module | Responsibility |
|---|---|
| io | STL and OBJ mesh import |
| render | OpenGL rendering and camera |
| input | Mouse, keyboard and object selection |
| supports | Support generation and validation |
| slicing | Geometric slicing and layer generation |
| optimization | Automatic support optimization |
| export | Printer-specific file generation |

Future modules will be introduced incrementally.

## 4. Dependency Rules

- The graphical interface may depend on the core.
- Tests may depend on the core.
- The core must not depend on Qt or OpenGL.
- Mathematical operations must be independently testable.
- External libraries must not unnecessarily define
  the internal domain representation.

## 5. Mathematical Conventions

- Right-handed Cartesian coordinate system.
- Three-dimensional Euclidean space.
- Z is the vertical axis.
- Lengths are measured in millimeters.
- Double precision is used in the mathematical core.
- Single precision may be used for GPU rendering.
- Meshes are represented by triangles.
- Matrix operations use column vectors.
- Original mesh vertices use local coordinates.
- Object transformations are stored separately.

## 6. Build Plate

The build plate lies on the plane Z = 0 and is
centered at the origin of the XY plane.

For width W, depth D and optional maximum height H:

- X ranges from -W/2 to W/2.
- Y ranges from -D/2 to D/2.
- Z ranges from 0 to H, when H is defined.

The build plate is a geometric reference and must
not be included in the sliced mesh.

STL and OBJ models are initially interpreted in
millimeters. Explicit unit conversion will be
supported in future versions.

## 7. Object Transformations

Original mesh vertices must remain unchanged during
object manipulation.

The planned transformation convention is:

    p_world = M * p_local

    M = T * R * S

Where:

- T is the translation matrix.
- R is the rotation matrix.
- S is the scaling matrix.
- M is the resulting transformation matrix.

These transformations use homogeneous coordinates.

## 8. Mathematical Core

The current mathematical core implements:

- Three-dimensional vector representation.
- Dot product.

Future operations include:

- Vector addition and subtraction.
- Cross product.
- Euclidean norm.
- Vector normalization.
- Matrix operations.
- Geometric intersections.
- Barycentric coordinates.

## 9. Numerical Precision

The initial absolute tolerance for dot product
unit tests is 1e-9.

This tolerance is specific to the current tests.

Future geometric algorithms must define tolerances
according to their scale and numerical requirements.

## 10. Build System

The project uses CMake and Ninja.

Available build options:

- SLICER_BUILD_GUI: enables the Qt application.
- BUILD_TESTING: enables automated tests.

The mathematical core is compiled as a static
library named slicer_core.

## 11. Testing Strategy

Mathematical functions must be tested independently
of the graphical interface.

CTest manages the execution of automated tests.

Future testing categories include:

- Unit tests.
- Integration tests.
- Regression tests.
- Performance tests.

## 12. Development Principles

- Incremental implementation.
- Modular architecture.
- Separation of concerns.
- Mathematical correctness.
- Reproducible builds.
- Explicit documentation of assumptions.
- Validation before optimization.

## 13. Open Technical Decisions

The following decisions will be evaluated in
future development phases:

- Target printing technology.
- Geometric tolerance policies.
- Additional mathematical libraries.
- Structural optimization models.
- Printer export formats.
- Software licensing.