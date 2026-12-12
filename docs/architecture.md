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
| core/math | Vector and matrix operations |
| core/geometry | Indexed meshes, primitives, geometric analysis and topology |
| io | ASCII and binary STL mesh import |
| ui | Graphical user interface and OpenGL viewport |
| render | CPU-side attribute preparation and OpenGL rendering |
| tests | Automated tests |
| docs | Technical documentation |

### Rendering Pipeline

The rendering module separates CPU-side attribute
preparation from GPU resource management.

RenderMesh converts indexed triangular meshes into
expanded, interleaved vertex attributes.

Each graphical vertex contains three position
components and three normal components.

The original mesh remains unchanged.

Faces with a zero computed normal are skipped during
render data preparation and counted explicitly.

The Renderer manages shader programs, vertex array
objects, vertex buffers and transformation uniforms.

The current implementation uses glDrawArrays instead
of an index buffer because triangle attributes are
fully expanded for flat shading.

The Viewport manages the OpenGL context and
presents the rendered scene.

The vertex shader applies the model-view-projection
transformation.

The fragment shader implements ambient and diffuse
Lambert lighting in world coordinates.

Depth testing resolves surface visibility.
Back-face culling is enabled for the outward-oriented
reference cube.

The current model transformation is the identity matrix.
The reference camera is fixed and uses perspective
projection with a viewport-dependent aspect ratio.

Non-uniform model scaling will require an appropriate
inverse-transpose normal transformation.

### Mesh Import

The io module provides file-based mesh import
independently of the graphical application.

The StlReader module supports ASCII and binary STL
representations through the readStl function.

The public import interface accepts a
std::filesystem::path and returns a StlImportResult.

The import result contains:

- An indexed triangular Mesh.
- The detected STL representation.
- The number of binary triangle records with
  nonzero attribute fields.

#### Format Detection

Binary STL uses an 80-byte header, a 4-byte
triangle count and 50 bytes per triangle.

The expected file size is:

    B = 84 + 50 * F

The expected size is calculated using unsigned
64-bit arithmetic to prevent 32-bit overflow.

Binary size matching takes priority over the ASCII
solid keyword because binary headers may also
begin with solid.

If the binary size does not match, the reader
checks for a compatible ASCII header.

The selected parser validates the complete file.
Parser errors do not trigger automatic format
reinterpretation.

#### ASCII STL

The ASCII parser supports a single solid block
containing triangular facets.

Each facet requires:

- A declared normal vector.
- An outer loop directive.
- Exactly three vertex directives.
- An endloop directive.
- An endfacet directive.

The parser uses lowercase directives organized
by line.

Spaces, horizontal tabs, blank lines, LF and CRLF
line endings are supported.

Solid names are optional and are not used as
geometric identifiers.

Opening and closing solid names do not need
to match.

Numeric values are parsed directly into double
precision using std::from_chars.

Numeric parsing is independent of system locale
and requires complete token consumption.

UTF-8 byte order marks, non-ASCII characters,
multiple solid blocks and unexpected trailing
content are not supported.

#### Binary STL

Binary records are decoded explicitly using
little-endian byte ordering.

IEEE 754 single-precision coordinates are
decoded using std::bit_cast and converted
to double precision.

Triangle records are processed sequentially
without loading the entire file into memory.

Nonzero attribute fields are counted but their
contents are not interpreted.

Nonstandard binary color extensions are
outside the current scope.

#### Exact Vertex Indexing

STL stores independent triangle vertices rather
than globally indexed mesh connectivity.

Both STL parsers use a common vertex indexer
to reconstruct shared vertex indices.

Vertices are identified through exact numerical
equality of their three coordinates.

Positive and negative zero are treated as equal
when constructing vertex lookup keys.

The original coordinates of the first occurrence
are preserved.

A hash table maps coordinate keys to mesh indices.

Vertex indices follow deterministic first-occurrence
ordering.

No approximate coordinate matching, rounding
or tolerance-based vertex welding is performed.

Exact coordinate matching may connect geometrically
coincident parts whose original separation cannot
be recovered from the STL representation.

#### Validation Policy

The import process preserves triangle order,
face winding, duplicate faces and degenerate
triangles.

Declared facet normals are validated for finiteness
but are not stored in the resulting mesh.

Geometric normals are derived from vertex winding.

Non-finite coordinates, malformed records,
invalid numeric tokens and files containing
no triangles are rejected.

Invalid or incomplete files do not produce
partially imported results.

Structural import errors are reported through
exceptions.

ASCII parsing errors include line numbers.
Binary record errors include triangle numbers
when applicable.

Successful import does not establish geometric
validity, topological validity or printability.

Geometric and topological diagnostics remain
separate operations.

STL coordinates are interpreted in millimeters
without automatic unit conversion.

#### Computational Complexity

Let B represent file size, F the number of
triangles, V the number of unique vertices
and L the maximum ASCII line length.

Average import time complexity is O(B + F).

Worst-case time complexity is O(B + F^2)
because vertex indexing uses a hash table.

Total space complexity is O(V + F + L).

Binary record decoding requires constant
additional buffer space.

Configurable import size limits, performance
benchmarks and broader exporter compatibility
will be evaluated when required.

## 3. Future Modules

| Module | Responsibility |
|---|---|
| input | Mouse, keyboard and object selection |
| supports | Support generation and validation |
| slicing | Geometric slicing and layer generation |
| optimization | Automatic support optimization |
| export | Printer-specific file generation |

Future modules will be introduced incrementally.

The existing io module will be extended with
OBJ import and a common mesh loading interface.

Graphical file selection and scene replacement
will be introduced during application integration.

## 4. Dependency Rules

- The graphical interface may depend on the core.
- Tests may depend on the core, mesh import and CPU-side rendering data.
- The core must not depend on Qt or OpenGL.
- Mesh import may depend on the core.
- Mesh import must not depend on Qt, OpenGL or rendering modules.
- CPU-side rendering data may depend on the core.
- CPU-side rendering data must not depend on Qt or OpenGL.
- GPU resource management requires a current OpenGL context.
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

The mathematical core implements three-dimensional
Euclidean vector operations using double precision.

### Vector Operations

| Function | Operation | Return type |
|---|---|---|
| dot | Euclidean dot product | double |
| add | Vector addition | Vector3 |
| subtract | Vector subtraction | Vector3 |
| scale | Scalar multiplication | Vector3 |
| cross | Cross product | Vector3 |
| squaredNorm | Squared Euclidean norm | double |
| norm | Euclidean norm | double |
| normalize | Vector normalization | std::optional<Vector3> |

All operations preserve their input vectors.

Vector addition and subtraction require compatible
units and a common coordinate system.

Dot and cross products use the product of the
input units. The squared norm uses squared units,
while the Euclidean norm preserves the input units.

Normalization produces a dimensionless unit vector.

Zero vectors and vectors containing non-finite
components are rejected during normalization.
Invalid normalization returns std::nullopt.

All current vector operations have constant time
and auxiliary space complexity.

Future mathematical and geometric operations include:

- Geometric intersections.
- Barycentric coordinates.
- Mesh volume calculations.
- Robust geometric predicates.
- Advanced mesh validation and repair.

### Matrix Operations

The Matrix module implements double-precision
4x4 matrices and homogeneous vectors.

Matrices use column-major storage and
column-vector mathematics.

The default Matrix4 contains sixteen zero values.

Matrix elements are accessed using zero-based
row and column indices.

| Function | Responsibility |
|---|---|
| identity | Identity matrix construction |
| multiply | Matrix-matrix multiplication |
| transform | Matrix-vector multiplication |
| translation | Translation matrix |
| scaling | Scaling matrix |
| rotationX | Right-handed X-axis rotation |
| rotationY | Right-handed Y-axis rotation |
| rotationZ | Right-handed Z-axis rotation |
| lookAt | World-to-camera transformation |
| perspective | OpenGL perspective projection |

All current matrix operations have constant time
and auxiliary space complexity because matrix
dimensions are fixed.

Homogeneous points use w = 1 and directions use w = 0
when applying affine transformations.

The transform function preserves all four components
and does not perform perspective division.

Translation offsets are measured in millimeters.
Scaling factors are dimensionless.
Rotation angles are expressed in radians.

The view matrix uses a right-handed camera system
with a negative local Z viewing direction.

Perspective projection uses positive near and far
clipping distances and an NDC depth range of [-1, 1].

The rendering transformation is:

    p_clip = P * V * M * p_local

Matrix coefficients are converted to single precision
at the rendering boundary.

Determinants, inverse matrices, orthographic
projection and additional transformation operations
will be introduced when required by later algorithms.

### Indexed Mesh Representation

The geometry module represents triangular surface
meshes using separate vertex and face containers.

Each vertex stores three double-precision coordinates
in the local coordinate system, measured in millimeters.

Each triangular face contains three vertex indices.

The mesh preserves the original vertex positions,
duplicate coordinates and face winding.

Non-finite coordinates and out-of-range vertex
indices are rejected during insertion.

Geometric degeneracy is preserved for subsequent
diagnostics. Structural validity does not imply
geometric or topological validity.

Mesh storage is independent of Qt and OpenGL.

The mesh provides read-only access to its internal
containers and controlled insertion methods.

Storage complexity is O(V + F), where V is the
number of vertices and F is the number of faces.

### Mesh Primitives

The MeshPrimitives module generates reference
geometries using the indexed Mesh representation.

The makeCube function constructs a cube centered
at the local coordinate origin.

The side length is expressed in millimeters and
must be finite, positive and representable using
symmetric double-precision coordinates.

The generated cube contains:

- Eight shared geometric vertices.
- Twelve triangular faces.
- Eighteen unique topological edges.
- One edge-connected face component.
- Outward-facing winding.
- No boundary or non-manifold edges.

For a cube with side length L, the expected
surface area is 6 * L^2.

The cube is used as an integration reference for
geometry, topology and rendering tests.

Additional primitives will be introduced when
required by support generation and other
geometric algorithms.

### Mesh Geometry

The MeshGeometry module provides geometric analysis
without modifying the original mesh.

| Function | Responsibility | Complexity |
|---|---|---|
| faceNormalVector | Unnormalized face normal | O(1) |
| faceUnitNormal | Unit face normal | O(1) |
| faceArea | Triangle area | O(1) |
| surfaceArea | Sum of triangle areas | O(F) |
| boundingBox | Axis-aligned bounding box | O(V) |
| AABB::center | Bounding box center | O(1) |
| AABB::dimensions | Bounding box dimensions | O(1) |
| isFaceDegenerate | Area-based degeneracy check | O(1) |
| countDegenerateFaces | Count degenerate faces | O(F) |

All geometric calculations use local coordinates.

Unnormalized face normals are expressed in mm^2,
while unit normals are dimensionless.

Face areas and surface areas are expressed in mm^2.

Surface area accumulation uses Kahan compensated
summation to reduce floating-point rounding errors.

The axis-aligned bounding box includes all stored
vertices, including vertices not referenced by faces.

Bounding box centers are calculated using std::midpoint
to avoid unnecessary intermediate overflow.

The bounding box center is not necessarily the
geometric centroid or center of mass.

### Mesh Topology

The MeshTopology module analyzes connectivity
using the original vertex indices.

Each undirected edge is identified by a canonical
pair of vertex indices:

    edge = (min(a, b), max(a, b))

Edge incidence records preserve the original
orientation of each incident face.

The topology report includes:

- Unique edges.
- Edge-to-face incidences.
- Face-to-edge relationships.
- Boundary edge count.
- Two-face edge count.
- Non-manifold edge count.
- Inconsistent winding edge count.
- Connected face components.
- Faces excluded due to repeated vertex indices.

The edge classification is based on the number
of incident faces.

| Incident faces | Classification |
|---|---|
| 1 | Boundary edge |
| 2 | Two-face edge |
| More than 2 | Non-manifold edge |

Local winding consistency is evaluated on edges
with exactly two incident faces.

Connected face components are identified using
breadth-first search through edge incidences.

Each edge is processed only once during the search,
avoiding explicit quadratic adjacency structures
for highly non-manifold edges.

Topology analysis uses a hash table for edge lookup.

Average time complexity is O(F).
Worst-case time complexity is O(F^2).
Space complexity is O(F + E).

The adjacentFaces function returns sorted and unique
neighboring face indices.

Connectivity is defined through shared edges.
Vertex-only contact does not establish face adjacency.

Faces with repeated vertex indices are excluded
from topology analysis but preserved in the mesh.

Geometrically coincident vertices with distinct
indices remain topologically distinct.

Topology reports must be rebuilt after changes
to mesh connectivity.

### Validation Limitations

Structural, geometric and topological validity
are evaluated separately.

The current diagnostics do not establish complete
mesh printability or solid validity.

Additional validation will be required for:

- Duplicate faces.
- Non-manifold vertices.
- Self-intersections.
- Global surface orientation.
- Enclosed volume.
- Printer-specific geometric constraints.

No automatic mesh repair or vertex welding is
performed by the analysis modules.

## 9. Numerical Precision

The mathematical core uses double precision.

The Euclidean norm is calculated using std::hypot
to reduce intermediate overflow and underflow.

Normalization rescales the input vector before
calculating its magnitude, improving numerical
stability for extreme component values.

The squared norm uses the dot product directly
and requires representable intermediate results.

Small-scale dimensionless unit tests use a default
absolute tolerance of 1e-9.

Tests involving extreme magnitudes define specific
tolerances appropriate to their reference values.

These numerical test tolerances are not global
geometric tolerances.

Future geometric algorithms must define tolerances
according to their units, scale and numerical
requirements.

The mathematical core does not apply implicit
geometric corrections or degeneracy thresholds.

Area-based degeneracy analysis requires an explicit
finite and non-negative tolerance in mm^2.

A face satisfies the degeneracy criterion when
its computed area is less than or equal to the
provided threshold.

A zero tolerance identifies numerically zero areas.

Unit normal calculations do not apply an implicit
geometric degeneracy tolerance.

Non-finite intermediate geometric results caused
by overflow are reported through exceptions.

Floating-point cancellation and underflow remain
limitations of the current geometric algorithms.

The lookAt function uses a dimensionless angular
threshold of 1e-12 to reject nearly parallel
forward and up directions.

This camera-specific threshold is not a global
geometric tolerance.

Matrix multiplication and vector transformations
require finite inputs and reject non-finite results.

Double-precision coordinates and matrix coefficients
are converted to single precision for GPU rendering.

Values exceeding the float range are rejected
before conversion.

Single-precision conversion may reduce geometric
accuracy for extreme dimensions or closely
spaced coordinates.

## 10. Build System

The project uses CMake and Ninja.

Available build options:

- SLICER_BUILD_GUI: enables the Qt application.
- BUILD_TESTING: enables automated tests.

The mathematical core is compiled as a static
library named slicer_core.

CPU-side rendering data preparation is compiled
as a separate static library named slicer_render_data.

The slicer_render_data target depends on slicer_core
but does not require Qt or OpenGL.

Mesh import is compiled as a separate static
library named slicer_io.

The slicer_io target depends on slicer_core
but does not require Qt or OpenGL.

All three static libraries are available when
SLICER_BUILD_GUI is disabled.

Qt and OpenGL dependencies remain restricted to
the graphical application target.

Shader sources are embedded as Qt resources.

## 11. Testing Strategy

Mathematical functions must be tested independently
of the graphical interface.

CTest manages the execution of automated tests.

The current test executables are:

| Executable | Responsibility | Test cases |
|---|---|---|
| vector_tests | Fundamental vector operations | 69 |
| mesh_tests | Indexed mesh structural integrity | 21 |
| mesh_geometry_tests | Geometric calculations | 63 |
| mesh_topology_tests | Edge incidence and connectivity | 35 |
| matrix_tests | Homogeneous matrix transformations | 50 |
| mesh_primitives_tests | Primitive mesh construction | 28 |
| render_mesh_tests | CPU-side rendering attributes | 12 |
| stl_reader_tests | ASCII and binary STL import | 59 |
| Total | | 337 |

Each executable reports individual test results
and returns a nonzero exit code if any test fails.

The test suite includes ordinary geometric cases,
degenerate geometry, invalid arguments, numerical
overflow and disconnected mesh components.

The cube provides an integration reference for
mesh construction, geometry, topology and
rendering attribute preparation.

The matrix tests validate the complete
model-view-projection transformation.

CPU-side rendering attribute tests do not require
a graphical context.

STL import tests generate controlled ASCII and
binary fixtures in an exclusive temporary directory.

Temporary files are removed through RAII when
the test directory object is destroyed.

The binary test suite includes manually encoded
IEEE 754 records to independently validate
little-endian decoding.

The STL test suite validates:

- Format detection.
- ASCII syntax and numeric parsing.
- Binary record decoding.
- Exact vertex indexing.
- Preservation of face order and winding.
- Duplicate and degenerate triangles.
- Geometry and topology integration.
- CPU-side rendering attribute compatibility.
- Binary attribute metadata.
- Invalid and incomplete files.
- Filesystem access.

STL tests do not require Qt or OpenGL.

GPU integration is currently validated through
manual application execution, shader compilation
logs, buffer size verification and visual inspection.

Automated GPU integration tests, additional
regression tests and performance benchmarks
will be introduced as required.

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