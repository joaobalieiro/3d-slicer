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
| core/math | Vector operations, homogeneous matrices, matrix inversion and unit quaternion rotations |
| core/scene | Object poses, pivot-based transformations, world-space bounding boxes and transactional spatial state updates |
| core/geometry | Indexed meshes, primitives, geometric analysis and topology |
| core/camera | Orbital camera, scene framing and adaptive perspective clipping |
| io | STL and OBJ mesh import, polygon triangulation and imported model metadata |
| ui | File selection, active model management, information panel and OpenGL viewport |
| render | Mesh and spatial reference attribute preparation and OpenGL rendering |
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

Positions are quantized to single precision before
validating the resulting triangle geometry.

Face normals are recalculated from the quantized
positions using double-precision arithmetic.

Precision-induced triangle collapse or orientation
reversal rejects the entire graphical conversion
without modifying the original mesh.

Attribute capacity is validated before allocation
using container capacity and caller-specific
graphics API constraints.

When the original face count exceeds the supported
capacity, renderable faces are counted separately
to avoid unnecessary rejection of degenerate geometry.

No arbitrary application-level memory budget is imposed.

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
Back-face culling is enabled for imported triangular
meshes using counterclockwise front-face winding.

The original face winding is preserved during import.
Open surfaces and incorrectly oriented faces may
therefore disappear when viewed from the back.

The current model transformation is the identity matrix.

The Renderer exposes validateTransformation to check
the numerical representability of the initial model,
view and projection transformation before replacement.

Both renderers share the toGpuMatrix function
defined in GpuMatrix.hpp.

This function converts double-precision matrices
to sixteen single-precision coefficients while
preserving column-major storage.

Non-finite coefficients and values outside the
float range are rejected before conversion.

The conversion function is independent of Qt,
OpenGL and GPU resources.

Renderer::validateTransformation uses the same
conversion policy as graphical rendering.

Successful conversion does not guarantee exact
single-precision geometry or rasterization accuracy.

The Viewport owns an interactive orbital camera and
provides view and projection matrices to the Renderer.

The Renderer does not manage camera state or process
mouse and keyboard events.

Camera interaction updates transformation uniforms
without reconstructing vertex buffers or modifying
the original mesh geometry.

Perspective projection uses a viewport-dependent
aspect ratio and adaptive clipping planes.

Lighting remains fixed in world coordinates and
does not follow the camera orientation.

Non-uniform model scaling will require an appropriate
inverse-transpose normal transformation.

### Spatial Reference Rendering

The spatial reference subsystem provides a fixed
Cartesian grid and colored coordinate axes.

Reference geometry is independent of triangular
mesh geometry and does not participate in slicing,
topological analysis or object manipulation.

The subsystem separates CPU-side line generation
from GPU resource management.

#### Reference Grid Geometry

The current reference grid occupies a 100 x 100 mm
region centered at the world origin on the XY plane.

The grid coordinates satisfy:

    -50 <= x <= 50
    -50 <= y <= 50
    z = 0

The spacing between adjacent grid lines is 10 mm.

Major grid lines occur every 50 mm.

For integer indices i from -5 to 5, excluding zero,
the X-parallel line endpoints are:

    P1 = (-50, 10 * i, 0)
    P2 = ( 50, 10 * i, 0)

The Y-parallel line endpoints are:

    P1 = (10 * i, -50, 0)
    P2 = (10 * i,  50, 0)

Coordinates are calculated directly from integer
indices instead of accumulating floating-point
increments.

The central grid lines are replaced by the
corresponding Cartesian axes to avoid duplicate
overlapping segments.

The coordinate axes are defined as:

| Axis | Start point (mm) | End point (mm) |
|---|---|---|
| X | (-50, 0, 0) | (50, 0, 0) |
| Y | (0, -50, 0) | (0, 50, 0) |
| Z | (0, 0, 0) | (0, 0, 50) |

Only the positive Z axis is represented.

The current grid configuration is a visual
reference and does not constrain printable
object dimensions.

#### Reference Colors

Reference line colors are stored as normalized
RGB components in the interval [0, 1].

The current colors are defined using conventional
8-bit RGB values divided by 255.

| Element | RGB values |
|---|---|
| Minor grid lines | (80, 90, 102) |
| Major grid lines | (128, 139, 153) |
| X axis | (239, 68, 68) |
| Y axis | (34, 197, 94) |
| Z axis | (59, 130, 246) |

Both endpoints of each line segment contain the
same color.

Reference colors are independent of scene lighting
and camera orientation.

#### CPU-Side Reference Attributes

The ReferenceGrid structure stores expanded
line vertex attributes and their world-space AABB.

Each vertex record contains six interleaved
single-precision components:

    x, y, z, red, green, blue

Every pair of consecutive vertices defines
one independent line segment.

The buildReferenceGrid function generates the
complete reference geometry independently of
Qt and OpenGL.

The current configuration contains:

| Element | Segments | Vertices |
|---|---|---|
| Minor grid lines | 16 | 32 |
| Major grid lines | 4 | 8 |
| Cartesian axes | 3 | 6 |
| Total | 23 | 46 |

The generated attribute array contains 276
floating-point components.

The world-space bounding box is:

    minimum = (-50, -50, 0)
    maximum = ( 50,  50, 50)

These bounds include the complete reference grid
and positive Z axis.

Reference bounds remain separate from printable
mesh bounds.

#### GPU Reference Resources

The ReferenceRenderer owns a dedicated shader
program, vertex array object and vertex buffer.

Reference attributes are uploaded once during
graphical resource initialization.

The vertex layout is:

| Attribute | Location | Components | Byte offset |
|---|---|---|---|
| Position | 0 | 3 floats | 0 |
| RGB color | 1 | 3 floats | 12 |

The vertex stride is 24 bytes when floats
occupy four bytes.

The current reference VBO contains 1104 bytes.

The renderer validates the attribute record layout,
finite numerical values, normalized color components
and supported GPU buffer and draw counts.

Reference geometry is rendered using glDrawArrays
with independent GL_LINES primitives.

The line width is one pixel.

The reference renderer does not require normals,
triangle indices or lighting calculations.

#### Reference Shaders

The reference.vert and reference.frag shaders
use GLSL 330 Core.

Reference positions are already expressed in
world coordinates.

The vertex shader applies:

    p_clip = P * V * p_world

The combined view-projection transformation is
uploaded through the uVP uniform.

Matrix coefficients are converted from double
precision to single precision after numerical
range validation.

The fragment shader directly outputs the
interpolator-provided flat RGB color with
an alpha component of one.

#### Shared Scene Rendering

The Viewport owns the ReferenceRenderer and an
optional mesh Renderer associated with the active
imported model.

The application initially displays only the
Cartesian grid and coordinate axes.

Spatial reference resources are initialized
independently of imported mesh resources.

Candidate mesh renderers are initialized locally
before ownership is committed to the viewport.

Initialization failure releases temporary
renderer resources while the OpenGL context
is still current.

The framebuffer is cleared once per frame.

When a mesh renderer is available, opaque
mesh geometry is rendered first.

Reference lines are rendered afterward using
the same view matrix, projection matrix and
depth buffer.

Depth testing prevents reference lines behind
visible mesh surfaces from being drawn over them.

Back-face culling affects triangular geometry,
not independent line primitives.

Camera movement updates transformation uniforms
without regenerating reference geometry or
reallocating its vertex buffer.

Graphical resources are released with the
corresponding OpenGL context current whenever
the context remains available.

Versioned OpenGL functions are acquired through
QOpenGLVersionFunctionsFactory for each context.

The Viewport retains a non-owning pointer to
the context-associated OpenGL functions.

This pointer is invalidated during graphical
cleanup and reacquired during initialization.

The active CPU-side model and camera state
are preserved during graphical resource cleanup.

If the OpenGL context is recreated, the retained
model is used to reconstruct its renderer.

A failed renderer reconstruction does not
discard the retained CPU-side geometry.

Graphical initialization and cleanup notify
the interface through graphicsStateChanged.

Notifications are delivered through queued Qt
connections to avoid interface updates during
OpenGL lifecycle callbacks.

#### Reference Bounds and Object Framing

The active ImportedModel stores the original
mesh bounding box and Cartesian dimensions.

The ObjectState module maintains the current
world-space bounding box independently of the
original imported geometry.

The Viewport stores spatial reference bounds
separately from object bounds.

World-space object bounds determine automatic
framing after successful import and explicit
framing through the F key.

The original local bounding box remains available
for metadata inspection, pivot definition and
restoration of the initial object pose.

Reference bounds are used only to extend the
perspective clipping interval.

The shared projection is obtained through the
OrbitCamera projectionMatrix overload accepting
additional world-space bounds.

The reference geometry does not change orbital
distance constraints, the camera target or
automatic framing calculations.

#### Computational Complexity

For N generated line segments, reference
attribute generation requires O(N) time.

Output attribute storage requires O(N) space.

The generation algorithm uses O(1) auxiliary
space, excluding the output array.

GPU attribute validation and initial buffer
upload process O(N) attribute records.

Reference transformation uniform preparation
requires constant time per frame.

No CPU-side reference geometry reconstruction
is required during normal camera interaction.

#### Current Limitations

The reference grid has fixed dimensions,
spacing and colors.

Configurable build plate dimensions, adaptive
grid spacing, numerical coordinate labels and
infinite grid rendering are deferred.

The grid and axes remain stationary in world
space and are not selectable objects.

The application no longer creates a demonstration
cube during graphical initialization.

Imported models retain their original coordinates
and may extend outside or below the reference grid.

Coplanar reference lines and mesh surfaces may
produce depth-buffer artifacts.

Automatic placement on the build plate will be
introduced during object manipulation.

### Interactive Orbital Camera

The OrbitCamera module provides mathematical camera
operations independently of Qt and OpenGL.

The Viewport owns the camera state and converts user
input into mathematical camera operations.

Camera interaction does not modify mesh coordinates,
object transformations or physical dimensions.

#### Orbital Representation

The camera uses a right-handed Cartesian coordinate
system with Z pointing upwards.

Its position is determined by the orbital target C,
distance r, azimuth theta and elevation phi.

The Cartesian camera position E is calculated as:

    E.x = C.x + r * cos(phi) * cos(theta)
    E.y = C.y + r * cos(phi) * sin(theta)
    E.z = C.z + r * sin(phi)

Positions and distances are measured in millimeters.
Angular quantities are expressed in radians.

The initial target is the world origin.

The initial camera position is approximately:

    E = (45, -60, 40)

The corresponding orbital distance is 85 mm.

The initial reference sphere encloses the
20 mm reference cube.

#### Camera Operations

| Method | Responsibility |
|---|---|
| target | Current orbital target |
| position | Cartesian camera position |
| distance | Current orbital distance |
| azimuth | Horizontal orbital angle |
| elevation | Vertical orbital angle |
| verticalFovRadians | Vertical field of view |
| orbit | Orbital rotation |
| pan | Translation in the viewing plane |
| zoom | Exponential distance adjustment |
| fitToBounds | Automatic scene framing |
| clippingPlanes | Adaptive clipping distances with optional additional bounds through an overload |
| viewMatrix | World-to-camera transformation |
| projectionMatrix | Perspective projection with original or extended clipping |

Orbital rotation preserves the target and distance.

Azimuth is wrapped into the interval [-pi, pi].

Elevation is restricted to the interval from
-89 degrees to 89 degrees.

The elevation restriction prevents singularities
when constructing the camera coordinate system
using a fixed world-up direction.

#### Camera Pan

Pan translates the orbital target in the
camera viewing plane.

The camera right and up vectors are obtained
from the first two rows of the view matrix.

The physical displacement per logical pixel
at the orbital target depth is:

    k = 2 * r * tan(FOV_y / 2) / H

Where H is the viewport height in logical pixels.

For a screen displacement (dx, dy), the target
translation is:

    delta_C = k * (-dx * right + dy * up)

The signs account for screen coordinates that
increase rightwards and downwards.

The orbital orientation and distance remain unchanged.

The reference geometry center is not translated.

The orbital target and reference geometry center
are stored separately.

#### Exponential Zoom

Zoom changes the orbital distance without modifying
the vertical field of view.

For a normalized wheel displacement w:

    r_new = r * exp(-0.15 * w)

Positive wheel displacement moves the camera towards
the target.

Negative wheel displacement moves the camera away
from the target.

The calculation is performed in logarithmic space
before applying distance constraints.

This prevents premature exponential overflow
and underflow for extreme wheel input.

Let R represent the reference sphere radius.

The permitted orbital distance interval is:

    r_min = 0.02 * R
    r_max = 10000 * R

These constraints are specific to camera navigation
and do not restrict physical mesh dimensions.

#### Automatic Scene Framing

Automatic framing uses the axis-aligned bounding
box of the scene geometry.

The orbital target is set to the bounding box center.

A conservative bounding sphere is constructed using
the maximum distance from the computed center
to either endpoint along each Cartesian axis.

For half-extents hx, hy and hz:

    R = hypot(hx, hy, hz)

For exactly symmetric half-extents, this radius
equals half the bounding box diagonal.

Using the maximum endpoint distance along each axis
accounts for possible midpoint rounding asymmetry.

Point-sized bounds use a fallback reference radius
of 1 mm.

Nonzero radii are bounded below by 1e-6 mm.

Let a represent the viewport aspect ratio.

The vertical and horizontal half-angles are:

    alpha_y = FOV_y / 2
    alpha_x = atan(a * tan(alpha_y))

The required orbital distance is:

    r = 1.10 * R / sin(min(alpha_x, alpha_y))

The smaller field of view determines the
conservative framing distance.

The factor 1.10 provides additional framing space.

The method updates the target, reference geometry
center, reference radius and orbital distance.

The existing orbital orientation is preserved.

Framing states exceeding the supported numerical
range or orbital distance constraints are rejected.

#### Adaptive Clipping Planes

The camera maintains a reference sphere for
perspective clipping calculations.

Let E represent the camera position, S the reference
geometry center and f the unit forward direction.

The signed depth of the sphere center is:

    d = dot(f, S - E)

A padded reference radius is defined as:

    R_padded = 1.10 * R

The positive near-plane floor is:

    near_floor = max(1e-4 * R, 1e-6 * r)

When the padded reference sphere is entirely in
front of the camera origin:

    near = max(near_floor,
               min(d - R_padded, 0.5 * r))

Otherwise:

    near = near_floor

The far clipping distance is:

    far = max(d, r) + R_padded

The clipping distances account for both the
reference geometry and the orbital target.

This separation is important after camera pan,
when the target no longer coincides with the
reference geometry center.

Clipping planes remain finite and satisfy:

    0 < near < far

Geometry intersecting the near clipping plane
may be partially clipped during extreme zoom.

Geometry behind the camera is not made visible
by extending the far clipping distance.

#### Additional Reference Clipping

The camera provides overloads of clippingPlanes
and projectionMatrix that accept additional
world-space bounding boxes.

The original clipping and projection interfaces
remain available with their existing behavior.

The additional bounds extend the original
perspective depth interval without modifying
the orbital camera state.

For a bounding box corner P, its signed depth
along the camera forward direction is:

    d = dot(f, P - E)

Where E is the camera position and f is the
unit forward direction.

Camera-space depth is an affine function of
world-space position.

Its extrema over an axis-aligned bounding box
occur at the eight bounding box corners.

The method evaluates all eight corners to
obtain minimumDepth and maximumDepth.

The original near and far clipping distances
are calculated using the existing scene-dependent
clipping policy.

When maximumDepth <= 0, the additional bounds
lie entirely behind or on the camera plane.

In this case, the original clipping interval
is returned unchanged.

When maximumDepth > 0 and minimumDepth <= 0,
the bounding box intersects the camera plane.

The near clipping distance becomes:

    near_extended = near_floor

When minimumDepth > 0, the extended near
clipping distance is:

    near_extended =
        max(near_floor,
            min(near_original,
                0.95 * minimumDepth))

For additional bounds containing positive depths,
the extended far clipping distance is:

    far_extended =
        max(far_original,
            1.05 * maximumDepth)

The depth margins provide additional space
between reference endpoints and clipping planes.

The original positive near-plane floor is shared
by both clipping interfaces.

The extended interval satisfies:

    0 < near_extended <= near_original

    far_extended >= far_original

Additional clipping cannot shrink the original
depth interval.

References with positive depths smaller than
the near-plane floor may still be clipped.

The additional projection overload preserves
the vertical field of view and viewport aspect
ratio while using the extended depth interval.

Additional bounds do not modify:

- Orbital target.
- Cartesian camera position.
- Orbital distance.
- Orbital orientation.
- Reference geometry center.
- Reference sphere radius.
- Zoom constraints.
- Automatic object framing.

Invalid bounding boxes and aspect ratios are
rejected through invalid_argument exceptions.

Non-representable displacement vectors, depth
values, clipping distances or projection
coefficients are rejected through overflow_error
exceptions.

Both overloads are const operations.

The additional clipping calculation evaluates
exactly eight corners and requires constant
time and auxiliary space.

The wider clipping interval may reduce
depth-buffer precision.

Extending the depth interval does not guarantee
that reference geometry lies inside the horizontal
or vertical field of view.

#### Projection and View Matrices

The camera reuses the mathematical lookAt and
perspective functions.

The world-up reference direction is:

    up = (0, 0, 1)

The vertical field of view is fixed at 45 degrees.

The projection aspect ratio depends on the
current viewport dimensions.

The perspective projection uses the OpenGL
normalized device coordinate depth range [-1, 1].

The complete rendering transformation remains:

    p_clip = P * V * M * p_local

Camera movement changes P and V without
modifying the model transformation M.

#### Numerical State Validation

Camera operations validate candidate states before
committing changes to the current state.

Invalid arguments and numerically unsupported
states are reported through exceptions.

Non-finite inputs, invalid bounding boxes,
unrepresentable distances and singular camera
configurations are rejected.

The previous camera state is preserved when
a modifying operation fails.

Numerical state validation checks the view matrix,
clipping planes and perspective projection.

Camera-specific distance limits and numerical
thresholds do not define general mesh tolerances.

Large finite world coordinates may lose sufficient
precision to make the Cartesian camera position
indistinguishable from its target.

Such numerically singular states are rejected.

Successful CPU-side camera calculations do not
guarantee GPU single-precision representability.

#### Graphical Interaction

The Viewport translates Qt input events into
camera operations.

| Input | Operation |
|---|---|
| Right mouse button drag | Orbital rotation |
| Middle mouse button drag | Camera pan |
| Vertical mouse wheel | Exponential zoom |
| F key without modifiers | Frame current scene |

The orbital sensitivity is 0.005 radians per
logical mouse pixel.

A wheel angle delta of 120 Qt units corresponds
to one normalized wheel step.

Fractional wheel steps are preserved.

Pixel-based scrolling uses a fallback scale of
120 logical pixels per normalized wheel step.

Orbital rotation takes priority when both camera
control buttons are pressed.

The viewport uses strong keyboard focus.

Scene framing ignores automatic key repetition.

The active imported model stores its geometric
bounds independently of visual reference bounds.

Orbital rotation, pan and zoom remain available
when no model is loaded.

The F key uses the active model bounds only
and performs no framing operation when no
model is available.

Reference bounds extend the perspective clipping
interval shared by both renderers.

Orbital rotation, pan and zoom operate on a
candidate copy of the current camera.

The validateCameraForRendering function checks
the extended perspective projection and GPU
matrix representability before committing
the candidate camera state.

Failed validation preserves the previous camera.

Successful camera updates request repainting
through QWidget::update().

OpenGL rendering commands remain within the
appropriate graphical context lifecycle.

Viewport resizing changes the projection aspect
ratio without automatically resetting the camera.

The empty scene initially uses the default
85 mm orbital distance.

Successful model import automatically frames
the active mesh while preserving the current
orbital orientation.

Explicit framing remains available through
the F key.

Automatic framing, explicit framing, orbital
rotation, pan and zoom prepare candidate cameras
before committing their state.

All these operations share the graphical camera
validation function.

The validation checks the current viewport aspect
ratio, extended reference clipping and GPU matrix
representability.

Viewport resizing still derives a new projection
from the existing camera state.

These checks do not guarantee exact GPU projection
or eliminate all single-precision rendering errors.

#### Computational Complexity

All current OrbitCamera operations have constant
time and auxiliary space complexity.

Automatic framing consumes an existing AABB
without traversing the source mesh vertices.

The initial bounding box calculation has O(V)
time complexity and constant auxiliary space.

Camera state updates do not rebuild GPU mesh buffers.

#### Current Limitations

The camera currently supports perspective projection
and target-centered orbital navigation.

Orthographic projection, free-flight navigation,
quaternion-based orientation and cursor-centered
zoom are outside the current scope.

Sphere-based framing is conservative and may leave
additional empty space around elongated geometry.

Adaptive clipping improves the useful depth range
but does not eliminate depth-buffer precision limits.

Lighting remains independent of camera orientation.

### STL Import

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

### OBJ Import

The ObjReader module implements the polygonal
subset of the Wavefront OBJ file format.

The readObj function accepts a
std::filesystem::path and returns an
ObjImportResult.

The import result contains:

- An indexed triangular Mesh.
- The original number of face declarations.
- The number of source polygons triangulated.

#### Supported Directives

| Directive | Responsibility |
|---|---|
| v | Geometric vertex positions |
| vt | Texture coordinate validation |
| vn | Declared normal validation |
| f | Face references and polygon triangulation |
| o | Ignored object metadata |
| g | Ignored group metadata |
| s | Ignored smoothing metadata |
| mtllib | Ignored material library reference |
| usemtl | Ignored material assignment |

The reader processes directives sequentially.

Spaces, horizontal tabs, blank lines, comments,
LF and CRLF line endings are supported.

Numeric values are parsed directly into double
precision using std::from_chars.

Numeric parsing is locale-independent and
requires complete token consumption.

Geometric vertices require three Cartesian
coordinates and may include an optional
homogeneous weight equal to one.

Texture coordinates may contain between one
and three finite components.

Declared normals must contain three finite
components.

Texture coordinates and declared normals are
validated but not stored.

External material files are not opened.

Unknown directives, unsupported geometric
entities, UTF-8 byte order marks and line
continuations are rejected.

Non-ASCII directive content is not supported.
Comments are discarded before ASCII validation.

#### Index Resolution

OBJ position, texture and normal indices
belong to independent element lists.

Positive indices are one-based.

Negative indices reference previously declared
elements relative to the current list size.

For a signed OBJ index i and a list containing
N elements, the internal index is:

    index = i - 1     if i > 0

    index = N + i     if i < 0

Zero and out-of-range indices are rejected.

Indices are initially parsed as signed 64-bit
integers.

Magnitude calculations avoid direct negation
of the minimum signed 64-bit integer.

All indices are resolved when the corresponding
face declaration is processed.

Forward references are not supported.

The supported face reference forms are:

- v
- v/vt
- v//vn
- v/vt/vn

All referenced attributes must exist even when
their values are not retained.

Every corner of a single face must use the
same reference form.

Different faces may use different forms.

#### Connectivity Preservation

Unlike STL, OBJ explicitly stores indexed
geometric connectivity.

Every declared position is inserted into
the Mesh in its original order.

Distinct indices remain distinct even when
their coordinates are numerically equal.

Unreferenced vertices are preserved.

No coordinate-based vertex welding is
performed during OBJ import.

Object and group declarations do not reset
the global position or attribute indices.

All supported polygonal geometry is imported
into a single Mesh.

Duplicate triangles, degenerate triangles
and inconsistent winding are preserved for
subsequent geometric and topological analysis.

#### Polygon Validation

Faces containing exactly three vertices
are inserted without polygon-specific
geometric validation.

Faces containing more than three vertices
must satisfy numerical planarity and strict
convexity criteria.

Let p_i represent the original position
of polygon vertex i.

The polygon is translated and normalized
using the characteristic scale:

    s = max(abs(p_i[j] - p_0[j]))

The maximum is evaluated over all polygon
vertices and Cartesian components.

Normalized auxiliary coordinates are:

    q_i = (p_i - p_0) / s

Zero scale and non-finite displacements
are rejected.

The reference normal is calculated from
the first three normalized vertices:

    n = cross(q_1, q_2)

The reference normal magnitude must exceed
the dimensionless threshold of 1e-12.

The reference normal is then normalized
to unit length.

Numerical planarity requires:

    abs(dot(unit_normal, q_i)) <= 1e-10

For each directed polygon edge, every
non-endpoint vertex must satisfy:

    edge = q_next - q_i

    relative = q_j - q_i

    dot(unit_normal, cross(edge, relative)) > 1e-12

This supporting-edge criterion validates
strict convexity of the projected polygon
and rejects unsupported concave, repeated,
collinear and self-intersecting contours.

The validation requires quadratic time
in the number of polygon vertices.

Normalized coordinates are used only
for validation.

Original geometric positions are never
projected, rounded or modified.

#### Polygon Triangulation

Validated polygons are triangulated using
a triangle fan anchored at the first vertex.

For a polygon containing n vertices,
the resulting triangles are:

    T_i = (v_0, v_i, v_(i+1))

For i ranging from 1 to n - 2.

Each supported polygon produces n - 2
triangles and introduces n - 3 diagonals.

No additional geometric vertices are created.

The original boundary ordering and winding
are preserved.

Internal diagonals use shared vertex indices
and opposite traversal directions between
their incident triangles.

For exactly planar convex polygons,
the triangulation preserves surface area.

Accepted nearly planar polygons retain
their original three-dimensional coordinates.

#### OBJ Validation Limitations

The current implementation does not support
general triangulation of concave polygons.

Numerically narrow or nearly degenerate
polygons may be rejected even when they
are mathematically valid.

The planarity and convexity thresholds
are dimensionless and specific to OBJ
polygon validation.

They are not global mesh tolerances.

Successful import does not establish
complete geometric validity, topological
validity or printability.

Finite coordinates accepted during import
may exceed the representable range of
subsequent geometric or GPU calculations.

Unsupported or malformed input produces
exceptions without returning a partial mesh.

Parser errors include source line numbers.

#### OBJ Computational Complexity

Let B represent file size, V the number
of geometric vertices, T the number of
generated triangles, K the largest source
face vertex count and L the maximum
input line length.

The total expected parsing and triangulation
time is:

    O(B + sum(n_i^2))

The sum includes source faces containing
more than three vertices.

Files containing only triangular faces
are processed in linear time relative
to file size.

Total space complexity is:

    O(V + T + K + L)

No coordinate hash table is required
for OBJ vertex indexing.

### Common Mesh Loading Interface

The MeshLoader module provides a unified
entry point for supported mesh formats.

The loadMesh function accepts a
std::filesystem::path and returns a
MeshLoadResult.

MeshFormat identifies the actual imported
representation:

- StlAscii
- StlBinary
- Obj
- Unknown

Unknown is the default format of a result that
has not been populated by a successful import.

Successful reader operations always return
the actual detected mesh format.

Default construction initializes all metadata
counters to zero and creates an empty mesh.

The standardized result contains:

| Field | Responsibility |
|---|---|
| mesh | Imported indexed triangular mesh |
| format | Actual imported representation |
| sourceFaceCount | Number of original source faces |
| triangulatedPolygonCount | Number of source polygons triangulated |
| nonZeroAttributeCount | Number of binary STL records with nonzero attributes |

Format-specific counters are zero when
they do not apply to the imported format.

MeshLoader selects the specialized reader
using the file extension.

Supported extensions are .stl and .obj.

ASCII extension matching is case-insensitive
and independent of system locale.

The original filesystem path is preserved.

STL ASCII and binary detection remains
the responsibility of StlReader.

MeshLoader does not attempt alternative
readers when the selected reader fails.

Specialized reader exceptions propagate
without replacing their diagnostic messages.

Mesh buffers are transferred to the common
result using move semantics.

No additional traversal or copy of the
mesh geometry is required.

The common interface preserves each reader's
original indexing and validation policies.

### Resource and Complexity Policy

The application does not impose arbitrary limits
on file size, line length, vertex count, triangle
count or polygon complexity.

Users determine the complexity of the models
they choose to process.

Actual capacity depends on available hardware,
address space, container capacity, numerical
representation and graphics API constraints.

Integer overflow prevention, index validation
and technical capacity checks remain mandatory.

Memory allocation failures may be reported
through standard C++ exceptions when recoverable.

Extreme resource consumption may cause prolonged
processing, interface unresponsiveness or
termination by the operating system.

The current application does not guarantee
successful processing of arbitrarily large meshes.

Future scalability improvements may introduce
chunked processing and multiple graphical buffers
without imposing arbitrary geometry limits.

MeshLoader, StlReader and ObjReader belong
to the slicer_io static library.

The import library does not depend on Qt,
OpenGL or rendering modules.

### Imported Model Representation

ImportedModel combines the original indexed
mesh with its source path, standardized import
metadata and cached geometric properties.

The structure belongs to the slicer_io library
and remains independent of Qt and OpenGL.

| Field | Responsibility |
|---|---|
| sourcePath | Original filesystem path |
| imported | MeshLoadResult containing the indexed mesh and import metadata |
| bounds | Axis-aligned bounding box of the original vertices |
| dimensions | Cartesian extents along X, Y and Z |

The loadImportedModel function delegates file
parsing to loadMesh.

The resulting mesh must contain vertices and
faces before model construction can succeed.

The bounding box is calculated from all stored
vertices, including unreferenced vertices.

For a bounding box with minimum and maximum
coordinates, the Cartesian dimensions are:

    dimensions = maximum - minimum

All geometric lengths are expressed in millimeters.

Zero-valued dimensions are valid for planar,
collinear and coincident geometry.

Dimension calculations reject non-representable
floating-point results through overflow_error.

The imported mesh is transferred using move
semantics rather than copying its vertex and
face containers.

Original coordinates, connectivity, winding,
duplicate vertices and degenerate faces remain
subject to the specialized reader policies.

Successful model import does not guarantee
geometric validity, topological validity,
printability or GPU representability.

The original reader exceptions propagate
without replacing their diagnostic messages.

The additional bounding box calculation has
O(V) time complexity and O(1) auxiliary space
complexity, excluding the imported model and
source path.

Cached geometric properties must be recomputed
if the underlying mesh geometry changes.

### Graphical Application Integration

The application currently supports one active
imported model.

The MainWindow organizes the file menu, central
viewport, status bar and model information panel.

The Viewport owns the active ImportedModel
through a unique ownership pointer to an
immutable model.

A separate ObjectState instance maintains
the editable spatial state of the object.

ObjectState borrows the original indexed mesh
through a constant reference.

The imported model must remain alive at a stable
memory address throughout the lifetime of the
corresponding object state.

Member declaration order ensures that ObjectState
is destroyed before the imported geometry owner.

Model replacement releases the previous object
state before releasing its referenced mesh.

This ownership strategy avoids duplicating vertex
and face containers during object manipulation.

The original indexed mesh is retained in CPU
memory independently of its graphical attributes.

The mesh Renderer owns the corresponding
GPU resources without retaining ownership
of the original model.

The ReferenceRenderer manages spatial reference
resources independently of the active model.

#### File Selection

The File menu provides the following commands:

| Command | Shortcut |
|---|---|
| Open Model | Standard Open shortcut, typically Ctrl+O |
| Exit | Ctrl+Q |

QFileDialog provides graphical selection of
STL and OBJ files.

The selected QString path is converted to
std::filesystem::path through UTF-16 to preserve
Unicode filenames on Windows.

Reader selection and format identification
remain the responsibility of slicer_io.

File selection cancellation does not modify
the active model or camera state.

Import operations are currently synchronous
and execute on the graphical interface thread.

#### Transactional Model Replacement

The Viewport replaceModel function receives
exclusive ownership of an independently
prepared candidate model.

The current model remains active during
candidate preparation.

The replacement procedure is:

1. Validate the graphical viewport state.
2. Copy the current orbital camera.
3. Construct the candidate object state.
4. Initialize the local pivot and identity pose.
5. Frame the candidate world-space bounding box.
6. Calculate the candidate view matrix.
7. Calculate the extended perspective projection.
8. Validate GPU transformation coefficients.
9. Activate the viewport OpenGL context.
10. Initialize a candidate mesh renderer.
11. Commit the renderer and object state.
12. Transfer ownership of the imported model.
13. Commit the validated camera.
14. Request a new graphical frame.

A failed preparation operation preserves the
previously active model, object state, renderer
and camera.

Ownership transfers preserve the memory address
of the imported mesh, maintaining the validity
of the reference stored by ObjectState.

A candidate renderer is destroyed before its
OpenGL context is released during exception
propagation.

QScopeGuard manages context release during
successful and unsuccessful replacement.

Once candidate preparation succeeds, ownership
is transferred without copying mesh buffers.

The previous renderer is destroyed while the
OpenGL context remains current.

Spatial reference resources are not rebuilt
during mesh replacement.

This policy temporarily retains both previous
and candidate model resources, increasing peak
memory consumption in exchange for transactional
replacement behavior.

#### CPU and GPU Representations

The CPU-side model retains its original indexed
triangular mesh with double-precision coordinates.

RenderMesh prepares expanded single-precision
position and normal attributes.

The temporary expanded attribute array is
released after renderer initialization.

For each renderable triangle, the current
vertex buffer requires:

    3 vertices * 6 floats * 4 bytes = 72 bytes

The total mesh vertex buffer size is:

    VBO_bytes = 72 * renderedTriangleCount

This expression describes only the expanded
vertex buffer, not total application memory.

Faces without a defined normal are excluded
from the graphical representation while
remaining present in the original mesh.

A model containing no renderable triangles
is rejected during graphical preparation.

#### Active Model Access

The Viewport activeModel function exposes
a read-only pointer to the currently loaded
ImportedModel.

Ownership remains with the viewport.

The pointer is invalidated by successful
model replacement or viewport destruction.

Interface components must not retain the
pointer across model replacement operations.

The original model and camera are independent
of the OpenGL resource lifecycle.

#### Model Information Panel

ModelInformationPanel is implemented as an
independent QDockWidget.

The panel is initially positioned on the
right side of the central viewport.

It displays the following information:

| Field | Data source |
|---|---|
| File | Source filename |
| Format | Detected MeshFormat |
| Vertices | Original indexed vertex count |
| Triangles | Original triangular face count |
| Width (X) | Cached X dimension |
| Depth (Y) | Cached Y dimension |
| Height (Z) | Cached Z dimension |

The panel does not own the imported mesh
or retain a persistent model pointer.

Information is obtained directly from the
committed model after successful replacement.

No additional traversal of the vertex or
face containers is required.

The original vertex count is independent of
the expanded graphical vertex count.

The displayed triangle count includes
degenerate faces retained by the importer.

Dimensions are formatted using ten significant
digits and the millimeter unit.

Formatting does not modify the original
double-precision geometric data.

Filenames are displayed as plain text to avoid
interpreting imported names as HTML.

The panel supports mouse-based text selection.

An empty scene displays an explicit no-model
message and placeholder values.

Successful replacement updates both the
information panel and main window title.

Import and renderer preparation failures
preserve the previous panel information
and window title.

The status bar and error dialog communicate
the outcome of the import operation.

Import and renderer preparation exceptions
are handled separately from presentation
exceptions occurring after model replacement.

A presentation failure does not invalidate
an already committed model.

Such failures are reported as information
update errors rather than unsuccessful imports.

Graphical initialization failures are exposed
through Viewport::graphicsError.

MainWindow displays a persistent graphical
availability indicator in the status bar.

The corresponding diagnostic remains available
through the indicator tooltip.

An initial deferred status check also detects
failures occurring before initializeGL is invoked.

#### Current Limitations

The current application is a single-model
mesh viewer.

Multiple simultaneous objects, object selection,
interactive object manipulation, configurable build
plates, support generation and slicing are deferred.

Synchronous imports may temporarily block
the graphical interface for large models.

The application does not yet provide import
progress reporting or cancellation during parsing.

Large models may exceed CPU or GPU memory
capacity during transactional replacement.

GPU range validation does not eliminate
single-precision rounding, cancellation or
depth-buffer precision limitations.

OpenGL context recreation has been manually
validated by transferring the viewport between
top-level windows and reconstructing its resources.

The test verifies preservation of the original
mesh and orbital camera state.

Physical GPU loss and driver failure recovery
have not been independently validated.

The current mesh renderer uses a single VBO.
Its capacity is constrained by QOpenGLBuffer
allocation and OpenGL draw count interfaces.

Multiple-buffer rendering remains a future
scalability improvement.

Model information updates are not atomic if
an exception interrupts presentation.

The current dock panel is an initial interface
component rather than the final application
navigation system.

## 3. Future Modules

| Module | Responsibility |
|---|---|
| input | Object selection and manipulation controls |
| supports | Support generation and validation |
| slicing | Geometric slicing and layer generation |
| optimization | Automatic support optimization |
| export | Printer-specific file generation |

Future modules will be introduced incrementally.

The existing io module supports STL and OBJ
import through a common mesh loading interface.

Graphical file selection, transactional scene
replacement and model information display
are available in the current application.

The final graphical interface will provide
a modular lateral navigation system with
dedicated workspaces for:

- Model information.
- Automatic support generation and optimization.
- Manual support placement and editing.
- Export configuration.

Workspace navigation must preserve the active
model and camera state.

Each workspace will expose the controls and
settings required by its corresponding module.

The central three-dimensional viewport remains
independent of the selected workspace.

The current information dock will evolve
into this modular interface incrementally.

## 4. Dependency Rules

- The graphical interface may depend on the core.
- Tests may depend on the core, mesh import and CPU-side rendering data.
- The core must not depend on Qt or OpenGL.
- The camera module may depend on core mathematics
  and geometric bounding boxes.
- Camera mathematics must remain independent of
  graphical input events and GPU resources.
- The graphical viewport owns the active imported
  model, camera state and graphical resources.
- The original model remains independent of
  the OpenGL context lifecycle.
- MainWindow coordinates file selection and
  requests transactional model replacement.
- The information panel reads committed model
  metadata without owning mesh geometry.
- The Renderer receives transformation matrices
  without depending on camera interaction logic.
- Mesh import may depend on the core.
- Mesh import must not depend on Qt, OpenGL or rendering modules.
- CPU-side rendering data may depend on the core.
- CPU-side rendering data must not depend on Qt or OpenGL.
- Spatial reference generation must remain independent
  of triangular mesh geometry and GPU resources.
- The ReferenceRenderer belongs to the graphical
  application and requires Qt and OpenGL.
- Mesh and reference renderers receive the same
  camera view and projection matrices.
- Spatial references must not participate in printable
  geometry calculations or automatic object framing.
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

The current application displays a fixed 100 x 100 mm
Cartesian reference grid on the XY plane.

This visual reference is not yet a configurable
physical build plate and does not enforce printer
volume constraints.

Configurable build plate dimensions and object
placement will be implemented in subsequent stages.

STL and OBJ models are initially interpreted in
millimeters. Explicit unit conversion will be
supported in future versions.

## 7. Object Transformations

Original mesh vertices must remain unchanged during
object manipulation.

The core/scene module implements object
transformations independently of mesh storage,
camera navigation and graphical resources.

### Transform Representation

The Transform class stores an absolute object
pose and a fixed local pivot.

The nested Pose structure contains:

| Property | Representation | Units |
|---|---|---|
| translation | Vector3 | Millimeters |
| rotation | Unit Quaternion | Dimensionless |
| scale | Vector3 | Dimensionless |

The initial pose uses zero translation, identity
rotation and unit scaling along all three axes.

The initial model matrix is therefore the identity
matrix, independently of the pivot position.

Importing a model preserves its original coordinates.

### Transformation Composition

The implementation uses homogeneous coordinates
and column vectors.

    p_world = M * p_local

The complete model transformation is:

    M = T(t) * T(c) * R(q) * S * T(-c)

Where:

- t is the world-space translation.
- c is the fixed local pivot.
- q is the orientation quaternion.
- R(q) is the corresponding rotation matrix.
- S contains the local scaling factors.

The transformation applies the following operations:

1. Translate the local pivot to the origin.
2. Apply local-axis scaling.
3. Apply the object rotation.
4. Restore the original pivot position.
5. Apply world-space translation.

The pivot is mapped to:

    c_world = c + t

Rotation and scaling therefore preserve the
translated pivot position.

### Affine Matrix Construction

The linear component is computed as:

    A = R(q) * S

The complete affine transformation can then
be expressed as:

    p_world = A * p_local + b

Where:

    b = t + (c - A * c)

This equivalent formulation reduces the number
of complete 4x4 matrix multiplications.

Grouping the pivot correction before adding the
world translation reduces avoidable precision
loss when the linear component is the identity.

### Pivot Definition

The initial pivot is the center of the original
local axis-aligned bounding box.

Each component is calculated using std::midpoint
through the existing AABB::center implementation.

The bounding box center is a geometric reference
independent of mesh density and face connectivity.

It may differ from the vertex centroid, surface
centroid or physical center of mass.

The pivot remains fixed in local coordinates
throughout the lifetime of the object state.

### Scaling Policy

Scaling factors must be finite and strictly positive.

Non-uniform scaling is supported by the mathematical
representation.

Zero scaling is rejected because it produces a
singular transformation.

Negative scaling and reflection are excluded from
the current object transformation policy.

Scaling controls are outside the initial graphical
manipulation scope.

### Incremental Transformations

Translation increments are expressed along fixed
world axes.

Rotation increments are composed through left
multiplication using unit quaternions.

    q_new = delta * q_current

Quaternion normalization limits accumulated
orientation drift during successive rotations.

The absolute pose remains independent of the
original vertex coordinates.

### Matrix Caching

Transform stores two validated matrices:

- The local-to-world model matrix.
- The world-to-local inverse matrix.

Both matrices are calculated during pose updates.

Read-only matrix access requires constant time
without additional matrix reconstruction.

The inverse matrix supports future coordinate
conversion, object selection and geometric
intersection operations.

### Transactional Transform Updates

The setPose operation validates the complete
candidate pose before replacing the current state.

Validation includes:

- Finite translation components.
- Finite and strictly positive scaling factors.
- Representable affine matrix coefficients.
- Successful model matrix inversion.
- Inverse residual validation.

The candidate matrices are constructed before
the stored pose and matrices are replaced.

A failed operation preserves the previously
validated transformation.

### ObjectState

ObjectState associates the original indexed
geometry with its editable spatial representation.

It maintains:

- A non-owning reference to the original mesh.
- The original local bounding box.
- The current Transform instance.
- Cached bounds of the linear transformation.
- The current world-space bounding box.

The mesh must remain alive and geometrically
unchanged while referenced by ObjectState.

ObjectState does not allocate a second vertex
container or duplicate face connectivity.

### World-Space Bounding Boxes

The world-space axis-aligned bounding box is
calculated from transformed mesh vertices.

For every stored vertex p_i:

    p_i_world = A * p_i + b

The minimum and maximum coordinates are determined
independently along each Cartesian axis.

All stored vertices participate in the calculation,
including vertices that are not referenced by faces.

This preserves consistency with the original
mesh bounding box and import metadata.

The calculation uses actual transformed vertices
to obtain tight axis-aligned bounds up to
floating-point precision.

Transforming only the eight corners of the original
bounding box could introduce unnecessary empty
space around asymmetric or rotated geometry.

### Bounding Box Cache

The cached linear bounding box contains the
component-wise extrema of:

    p_i_linear = A * p_i

For a fixed linear transformation, a change in
the affine translation component shifts every
vertex by the same displacement.

Consequently:

    minimum_world = minimum_linear + b
    maximum_world = maximum_linear + b

Pure translations reuse the cached linear bounds.

Rotation and scaling changes require a new traversal
of the original vertices.

The linear matrix coefficients are compared exactly.
A tolerance-based comparison could incorrectly reuse
stale bounds after small rotations of large geometry.

World-space bounds are reconstructed from the absolute
affine offset to avoid accumulated translation drift.

### Transactional Object State Updates

ObjectState prepares an independent candidate
transformation before updating its cached geometry.

The candidate operation:

1. Validates the requested pose.
2. Constructs the candidate transformation.
3. Determines whether the linear cache is reusable.
4. Recalculates linear bounds when required.
5. Calculates the final world-space bounds.
6. Validates the representability of all dimensions.
7. Commits the transformation and bounding boxes.

Finite bounding box endpoints alone do not guarantee
that their Cartesian differences are representable.

The dimensions are therefore validated before
the candidate state is committed.

A failed operation preserves the original pose,
transformation matrices and cached bounding boxes.

### State Restoration

Resetting the object restores zero translation,
identity rotation and unit scaling.

The original local pivot is preserved.

Both bounding box caches are restored directly
from the original imported bounds.

No vertex traversal or mesh reconstruction is
required during restoration.

### Computational Complexity

Let V denote the number of stored mesh vertices.

| Operation | Time | Auxiliary space |
|---|---|---|
| Transform construction | O(1) | O(1) |
| Pose validation | O(1) | O(1) |
| Model matrix construction | O(1) | O(1) |
| Inverse matrix construction | O(1) | O(1) |
| ObjectState construction with cached bounds | O(1) | O(1) |
| Pure translation | O(1) | O(1) |
| Rotation with updated world bounds | O(V) | O(1) |
| Scaling with updated world bounds | O(V) | O(1) |
| Bounding box query | O(1) | O(1) |
| Pose restoration | O(1) | O(1) |

The original mesh storage is excluded from
auxiliary space complexity because it is owned
by the imported model and remains unchanged.

### Current Integration Boundary

The mathematical representation supports
object transformations and world-space bounds.

The Viewport constructs the object state during
model replacement and uses its world bounds
for camera framing.

Dynamic model matrix rendering and interactive
pose controls remain subsequent integration tasks.

## 8. Mathematical Core

The mathematical core implements three-dimensional
Euclidean vector operations, homogeneous matrix
transformations and unit quaternion rotations
using double precision.

All mathematical modules remain independent of
Qt, OpenGL and external mathematics libraries.

The core provides reusable operations for geometry
processing, camera navigation, object transformations
and future computational geometry algorithms.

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
| transpose | Matrix transposition |
| inverse | General 4x4 matrix inversion |
| transformPoint | Homogeneous point transformation and perspective division |
| transformDirection | Affine direction transformation without translation |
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

#### Matrix Transposition

The transpose function exchanges matrix rows
and columns while preserving the original matrix.

Transposition operates on mathematical indices
independently of the underlying column-major
storage representation.

#### Matrix Inversion

The inverse function implements Gauss-Jordan
elimination with partial pivoting.

The algorithm operates on an augmented 4x8 matrix
containing the input matrix and the identity matrix.

For each pivot column, the algorithm:

1. Selects the remaining row with the largest
   absolute pivot coefficient.
2. Exchanges rows when necessary.
3. Normalizes the pivot row.
4. Eliminates the pivot coefficient from every
   other row.

Fused multiply-add operations reduce intermediate
rounding during elimination.

A zero pivot after partial pivoting indicates
that elimination cannot continue.

The implementation avoids a fixed absolute pivot
threshold because valid transformations may contain
coefficients with substantially different magnitudes.

The resulting inverse is validated in both
multiplication orders:

    A * inverse(A) ≈ I
    inverse(A) * A ≈ I

Residual validation uses scaled products and
a combined absolute and relative tolerance based
on double-precision machine epsilon.

The absolute component accommodates rounding errors
in entries whose expected value is zero.

The relative component accounts for the magnitude
of the terms involved in each matrix product.

The validation detects unacceptable residuals.
It does not provide a condition number estimate
or guarantee a small forward error for arbitrarily
ill-conditioned matrices.

Invalid inputs, singular matrices, unacceptable
residuals and non-representable intermediate results
are reported through exceptions.

The implementation has constant time and auxiliary
space complexity for the fixed 4x4 matrix dimension.

#### Point and Direction Transformations

The transformPoint function extends a three-dimensional
point using homogeneous coordinate w = 1.

After matrix multiplication, the resulting Cartesian
coordinates are recovered through perspective division:

    x = x' / w'
    y = y' / w'
    z = z' / w'

A zero homogeneous denominator is rejected.

Negative homogeneous denominators remain valid
for the mathematical transformation. Visibility
and clipping decisions belong to the corresponding
projection or rendering algorithms.

The transformDirection function extends a direction
using homogeneous coordinate w = 0.

Affine translation therefore has no effect on
the resulting direction.

The function requires an affine transformation
with the final mathematical row:

    [0, 0, 0, 1]

Direction transformations preserve the effect
of scaling and do not normalize their results.

Surface normals under non-uniform scaling require
the inverse-transpose transformation of the linear
component of the model matrix.

Determinants and orthographic projection remain
available for future implementation when required
by the corresponding algorithms.

### Quaternion Operations

The Quaternion module represents three-dimensional
rotations using double-precision unit quaternions.

The representation follows a right-handed Cartesian
coordinate system and stores components in
scalar-first order:

    q = (w, x, y, z)

The default quaternion represents the identity
rotation:

    q = (1, 0, 0, 0)

All components are dimensionless.

The quaternions q and -q represent the same
physical orientation.

| Operation | Responsibility |
|---|---|
| Quaternion | Identity construction and component normalization |
| fromAxisAngle | Rotation around an arbitrary nonzero axis |
| fromEuler | Construction from fixed-axis Euler angles |
| compose | Hamilton product and rotation composition |
| conjugate | Quaternion conjugation |
| inverse | Inverse unit quaternion rotation |
| toMatrix | Homogeneous rotation matrix construction |
| toEuler | Euler angle extraction |

#### Unit-Length Invariant

Quaternion components are private to preserve
the unit-length invariant.

Construction rejects non-finite components
and the zero quaternion.

Normalization first divides all components
by their largest absolute magnitude.

This rescaling avoids unnecessary overflow and
underflow when calculating the Euclidean norm
of finite components with extreme magnitudes.

The scaled quaternion has a norm between 1 and 2
before final normalization.

Rotation composition automatically normalizes
the resulting quaternion to limit accumulated
floating-point drift.

#### Axis-Angle Representation

An axis-angle rotation uses a normalized direction
u and a signed angle theta expressed in radians.

The resulting quaternion is:

    q = (cos(theta / 2), u * sin(theta / 2))

The input axis is normalized internally using
the existing Vector module.

Zero axes and non-finite inputs are rejected.

#### Rotation Composition

Quaternion composition uses the Hamilton product.

Given two quaternions:

    q1 = (w1, u)
    q2 = (w2, v)

Their product is:

    w = w1 * w2 - dot(u, v)

    xyz = w1 * v + w2 * u + cross(u, v)

The composition order follows the column-vector
convention used by the Matrix module.

The expression:

    q1.compose(q2)

applies q2 first and q1 second.

For an existing orientation q and an incremental
rotation delta, world-axis composition uses:

    q_new = delta.compose(q)

Local-axis composition uses:

    q_new = q.compose(delta)

Rotation composition is generally noncommutative.

#### Conjugation and Inversion

Quaternion conjugation preserves the scalar
component and negates the vector components.

    conjugate(q) = (w, -x, -y, -z)

Because Quaternion maintains unit length,
the inverse rotation is obtained directly
through conjugation.

    inverse(q) = conjugate(q)

This avoids general matrix inversion when
only an inverse rotation is required.

#### Homogeneous Rotation Matrices

The toMatrix function constructs a 4x4 homogeneous
rotation matrix compatible with Matrix4.

The upper-left 3x3 block contains the rotation.

The translation column is zero and the final
mathematical row is:

    [0, 0, 0, 1]

The resulting transformation preserves Euclidean
lengths and angles up to floating-point rounding.

#### Euler Angle Convention

Euler angles are expressed in radians within
the mathematical core.

The adopted convention uses rotations about
fixed world axes in the following composition:

    R = Rz(gamma) * Ry(beta) * Rx(alpha)

The X rotation is applied first, followed by
the Y rotation and finally the Z rotation.

The corresponding quaternion composition is:

    q = qz * qy * qx

Euler extraction returns angles in the ranges:

- X: [-pi, pi].
- Y: [-pi/2, pi/2].
- Z: [-pi, pi].

The extraction algorithm uses coupled half-angle
expressions and atan2 to recover the orientation
while reducing sensitivity near Euler singularities.

At positive or negative gimbal lock, the X angle
is set to zero and the Z angle absorbs the
remaining coupled rotation.

Different Euler angle combinations may represent
the same orientation.

The quaternion remains the authoritative
representation of the rotation.

Euler angles are suitable for numerical input
and display. Repeated conversion through Euler
angles should be avoided during incremental
rotation updates.

#### Computational Complexity

All quaternion operations use a fixed number
of scalar and vector operations.

Time complexity: O(1).

Auxiliary space complexity: O(1).

No dynamic memory allocation is required for
the quaternion representation or successful
rotation calculations.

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

It contains CPU-side triangular mesh attribute
preparation, spatial reference line generation
and shared GPU matrix conversion.

GpuMatrix.hpp provides a header-only numerical
utility independent of Qt and OpenGL.

The Renderer and ReferenceRenderer classes belong
to the graphical application target.

Both basic mesh shaders and reference line shaders
are embedded as Qt resources.

Mesh import is compiled as a separate static
library named slicer_io.

The slicer_io target depends on slicer_core
but does not require Qt or OpenGL.

It contains the specialized STL and OBJ readers,
the common MeshLoader interface and ImportedModel
construction.

The graphical application links slicer_core,
slicer_io and slicer_render_data.

MainWindow, Viewport and ModelInformationPanel
belong to the graphical application target.

Qt AUTOMOC is enabled for the application target
to generate the meta-object implementation
required by Viewport graphical state signals.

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
| matrix_tests | Homogeneous transformations, transposition and matrix inversion | 86 |
| quaternion_tests | Unit quaternion rotations, composition and Euler conversions | 8 |
| transform_tests | Pivot-based transformations, inverse operations and pose validation | 6 |
| object_state_tests | World-space bounding boxes, cache consistency and transactional object updates | 5 |
| mesh_primitives_tests | Primitive mesh construction | 28 |
| render_mesh_tests | CPU-side rendering attributes, graphics capacity and GPU matrix conversion | 28 |
| stl_reader_tests | ASCII and binary STL import | 59 |
| obj_reader_tests | OBJ import and polygon triangulation | 91 |
| mesh_loader_tests | Common mesh loading interface and default metadata initialization | 28 |
| orbit_camera_tests | Orbital camera mathematics and additional reference clipping | 83 |
| reference_grid_tests | Spatial reference geometry and attribute validation | 21 |
| imported_model_tests | Imported model metadata and module integration | 28 |
| Total | | 659 |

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

Additional matrix regression cases cover:

- Matrix transposition and double transposition.
- Identity and affine matrix inversion.
- Rotation and scaling inversion.
- Perspective projection inversion.
- Combined transformation inversion.
- Partial pivoting and row permutations.
- Singular and nearly dependent matrices.
- Extreme numerical magnitudes.
- Homogeneous point transformations.
- Perspective division and invalid denominators.
- Affine direction transformations.
- Translation independence for directions.
- Invalid inputs and numerical overflow.

Quaternion regression cases cover:

- Identity orientation.
- Normalization across extreme component magnitudes.
- Equivalent quaternion signs.
- Axis-angle construction.
- World-axis rotation composition.
- Euler angle composition and reconstruction.
- Inverse rotations and Euclidean length preservation.
- Positive and negative Euler singularities.
- Invalid quaternion components, axes and angles.

Rotation equivalence is evaluated through
the corresponding transformation matrices.

This comparison accommodates equivalent quaternion
signs and non-unique Euler angle representations.

The quaternion tests use an absolute tolerance
of 1e-12 for dimensionless rotation matrix
coefficients and the selected small-scale
length preservation case.

This tolerance is specific to these regression
cases and does not define a global geometric
acceptance policy.

CPU-side rendering attribute tests do not require
a graphical context.

The Phase 1 audit introduced sixteen additional
rendering regression cases.

Five precision regression cases validate:

- Coincident positions introduced by float conversion.
- Collinearity introduced by float conversion.
- Orientation reversal introduced by float conversion.
- Triangle collapse caused by float underflow.
- Preservation of valid translated triangles.

Six graphics capacity regression cases validate:

- Exact graphics buffer capacity.
- Insufficient byte capacity.
- Insufficient expanded vertex capacity.
- Empty meshes with zero graphics capacity.
- Exclusion of degenerate faces from required capacity.
- Fully degenerate meshes with zero graphics capacity.

Five GPU matrix regression cases validate:

- Identity matrix conversion.
- Column-major coefficient ordering.
- Positive and negative float range boundaries.
- Rejection of coefficients outside the float range.
- Rejection of non-finite coefficients.

These tests use small controlled geometries and
caller-specific technical capacity constraints.

No large memory allocations are required to
exercise the capacity rejection branches.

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

OBJ and MeshLoader tests use shared test
infrastructure defined in ImportTestSupport.hpp.

The shared infrastructure provides temporary
directory management, fixture writing, numerical
comparisons, exception validation and individual
test execution.

Temporary directories are acquired exclusively
and removed through RAII.

The OBJ test suite validates:

- Textual syntax and numeric precision.
- Positive and negative index resolution.
- Independent texture and normal references.
- Original indexed connectivity.
- Duplicate and degenerate triangles.
- Polygon triangulation and winding.
- Numerical planarity and strict convexity.
- Extreme polygon scales.
- Geometry and topology integration.
- CPU-side rendering attributes.
- Malformed and unsupported input.

The MeshLoader test suite validates:

- Reader selection by file extension.
- Case-insensitive extension matching.
- STL representation detection.
- Standardized import metadata.
- Numerical and structural equivalence with
  specialized readers.
- Filesystem paths containing spaces and Unicode.
- Unsupported and mismatched file extensions.
- Preservation of reader exception messages.
- Default initialization of mesh loading results.

OBJ and MeshLoader tests do not require
Qt or OpenGL.

The orbital camera test suite validates:

- Initial camera state and reference position.
- Orbital rotation and angular periodicity.
- Elevation constraints.
- Pan direction and displacement magnitude.
- Distance-dependent pan scaling.
- Exponential zoom and fractional wheel steps.
- Minimum and maximum orbital distances.
- Automatic framing across viewport aspect ratios.
- Translated, planar and elongated geometry.
- Point-sized and extremely small bounding boxes.
- Large finite geometry in double precision.
- Adaptive near and far clipping distances.
- Right-handed orthonormal camera coordinates.
- World-to-camera transformations.
- Perspective projection and NDC depth mapping.
- Invalid arguments and numerical overflow.
- Preservation of camera state after failed operations.

Framing tests transform all eight AABB corners
into clip coordinates and normalized device
coordinates.

Positive homogeneous W and valid NDC coordinates
are required for successful framing.

Exception tests verify the expected exception type
and exact preservation of the observable camera
state after a rejected operation.

The camera test executable depends only on
slicer_core and does not require Qt or OpenGL.

The additional clipping test cases validate:

- Bounds contained within the original depth interval.
- Independent near and far plane extension.
- Simultaneous extension of both clipping planes.
- Bounds behind or on the camera plane.
- Bounds intersecting the camera plane.
- Preservation of the positive near-plane floor.
- Clipping of the fixed spatial reference bounds.
- Depth validity after pan and orbital rotation.
- Preservation of perspective focal coefficients.
- Extended clipping plane mapping to NDC boundaries.
- Preservation of the observable camera state.
- Independence of framing and zoom constraints.
- Invalid bounds and aspect ratios.
- Numerical overflow in extended projections.

Analytical depth expectations are calculated
using a camera aligned with the positive X axis.

Additional integration cases use the view matrix
to independently validate camera-space depths.

The spatial reference grid test suite validates:

- Empty default reference data.
- Vertex, line and attribute counts.
- Expected GPU attribute storage size.
- Finite position and color components.
- Normalized RGB values.
- Equal endpoint colors for every segment.
- Absence of degenerate line segments.
- Absence of duplicate segments.
- Expected spatial bounds.
- Bounding box containment and tightness.
- Grid line positions and spacing.
- Minor and major line colors.
- Cartesian axis coordinates and colors.
- Deterministic attribute generation.

Duplicate line detection checks both possible
endpoint orders.

The duplicate detection test uses quadratic
pairwise comparison, independently of the
production generation algorithm.

Position attributes are compared exactly because
the current integer coordinates are representable
in single precision.

Color comparisons use an absolute tolerance
of 1e-7.

The reference grid test executable depends on
slicer_render_data and requires neither Qt
nor OpenGL.

The ImportedModel test suite contains 28 cases
distributed across four validation groups:

| Group | Test cases |
|---|---|
| File formats and source paths | 7 |
| Geometric metadata | 12 |
| Module integration | 4 |
| Error propagation | 5 |

The imported model tests validate:

- ASCII and binary STL model construction.
- OBJ model construction and triangulation metadata.
- Binary STL attribute metadata.
- Case-insensitive file extensions.
- Filesystem paths containing spaces and Unicode.
- Bounding boxes outside the world origin.
- Planar geometry and zero-valued dimensions.
- Inclusion of unreferenced vertices in bounds.
- Preservation of coordinates and face winding.
- Preservation of duplicate vertices and faces.
- Preservation of degenerate geometry.
- Extremely small and large finite dimensions.
- Three-dimensional model metadata.
- Exact equivalence with the common mesh loader.
- Preservation of source geometry during CPU-side
  render attribute preparation.
- Camera framing with additional spatial references.
- Independence of separately imported models.
- Unsupported extensions and missing files.
- Propagation of specialized reader diagnostics.
- Rejection of unrepresentable bounding box dimensions.

Binary STL fixtures are encoded independently
using explicit little-endian IEEE 754 records.

Geometric metadata is checked against analytically
known bounding boxes and Cartesian dimensions.

Small nonzero dimensions use a scale-appropriate
absolute tolerance rather than the ordinary
geometric test tolerance.

Camera integration tests transform all eight
model bounding box corners into normalized
device coordinates using the shared extended
perspective projection.

The imported_model_tests executable links
slicer_io and slicer_render_data.

The test executable requires neither Qt
nor an OpenGL context.

GPU integration is currently validated through
manual application execution, shader compilation
logs, buffer size verification and visual inspection.

Camera interaction is manually validated through
orbital rotation, pan, zoom, automatic framing,
viewport resizing and application shutdown.

Visual boundary tests include angular limits,
extreme zoom, recovery after displacement and
framing in narrow viewports.

Spatial reference rendering is manually validated
through grid and axis appearance, shared camera
transformations, depth-buffer occlusion and
independent object framing.

Reference rendering validation also includes
extreme zoom, viewport resizing, viewing the
grid from below and graphical resource cleanup.

Shader initialization logs and GPU buffer size
checks confirm the expected reference resource
configuration.

Application integration is additionally validated
through manual graphical execution.

The graphical validation procedure covers:

- Initial scene without a demonstration mesh.
- Camera navigation without an active model.
- STL and OBJ file selection.
- Successful imported model visualization.
- Automatic framing after import.
- Explicit framing using the F key.
- Successive model replacement.
- Preservation of the active scene when import
  or renderer preparation fails.
- Rejection of completely degenerate models.
- Preservation of Unicode filenames.
- Accurate model information display.
- Preservation of previous panel information
  after unsuccessful import.
- Viewport resizing and camera interaction.
- Independent spatial reference resources.
- Graphical resource cleanup on shutdown.

Validation includes controlled geometric
fixtures and larger representative meshes
with different geometric complexities.

Synthetic calibration and stress-test models
provide reproducible geometry and expected
dimensional information.

Automated tests currently validate CPU-side
model construction and module integration.

Graphical transaction behavior, Qt event
handling and GPU resource management remain
subject to manual validation.

Additional manual graphical regression procedures
introduced during the Phase 1 audit validate:

- Rejection of precision-induced triangle collapse.
- Preservation of the previously active model
  after a rejected graphical conversion.
- Camera navigation using validated candidate states.
- OpenGL context recreation between top-level windows.
- Reconstruction of the retained model renderer.
- Preservation of camera state during recreation.
- Visible diagnostics for incompatible contexts.

Temporary diagnostic modifications used during
manual validation are removed from production code.

The Phase 1 regression baseline contains
604 automated cases.

The Phase 2 mathematical and spatial state
expansion adds:

- 36 matrix regression cases.
- Eight quaternion regression cases.
- Six object transformation cases.
- Five object state and bounding box cases.

The current suite contains 659 individual cases
across sixteen CTest executables.

Transform regression coverage includes:

- Initial identity transformations.
- Non-origin pivot preservation.
- Local scaling and world translation.
- World-axis rotation composition.
- Inverse coordinate transformations.
- Reversal of incremental movements.
- Rejection of invalid scaling factors.
- Preservation of cached matrices after failure.
- Restoration of the original pose.

ObjectState regression coverage includes:

- Transformed cube bounds.
- Non-uniform scaling.
- Asymmetric geometry under rotation.
- Inclusion of unreferenced vertices.
- Repeated absolute translations.
- Bounding box dimension overflow.
- Transactional failure recovery.
- Preservation of original vertex coordinates.
- Restoration of original local bounds.

These tests operate independently of the
graphical interface and OpenGL context.

Local regression testing was reported successful
during development.

Graphical builds and independent headless builds
share the same mathematical implementation.

Automated GPU integration tests, physical context
loss tests and formal performance benchmarks
remain future validation activities.

### Continuous Integration

The workflow .github/workflows/ci.yml runs on
pushes and pull requests targeting main or develop,
and supports manual execution.

Each job builds all headless modules with C++20
and executes all registered CTest targets.

The current configuration registers sixteen
test executables, including independent
transformation and object state regression suites.

The first successful CI run (49144525373) validates
commit ade362c401622065963af48f5c432d703921951c
on 2026-12-13.

| Environment | Compiler | CTest result |
|---|---|---|
| Windows Server 2022 | MSVC 19.44.35230.0 | 13/13 passed |
| Ubuntu 24.04 | GCC 13.3.0 | 13/13 passed |
| Ubuntu 24.04 | Clang 18.1.3 with ASan and UBSan | 13/13 passed |

The instrumented build enables address, leak and
undefined behavior detection with fail-fast settings.
No sanitizer failures were reported by this run.

The original Phase 1 CI baseline comprised
604 individual test cases across thirteen
test executables.

The current mathematical and spatial state
expansion increases the suite to 659 individual
test cases across sixteen test executables.

CTest reports executable-level results.
Each executable returns failure if any case fails.

The graphical and headless clean local builds
were also validated during development.

CI results do not establish the absence of all
memory errors or undefined behavior. Qt event
handling and OpenGL resource management remain
outside the headless sanitizer coverage.

## 12. Development Principles
- Incremental implementation.
- Modular architecture.
- Separation of concerns.
- Mathematical correctness.
- Reproducible builds.
- Explicit documentation of assumptions.
- Validation before optimization.

## 13. Phase 1 Technical Audit

The Phase 1 technical audit evaluates mathematical
consistency, numerical robustness, memory ownership,
module independence and release readiness.

The audit identified seventeen technical items.

| ID | Description | Status |
|---|---|---|
| AUD-01 | Precision-induced triangle collapse | Resolved |
| AUD-02 | Application-level import limits | Rejected by design |
| AUD-03 | Graphics capacity validation before allocation | Resolved |
| AUD-04 | Default mesh metadata initialization | Resolved |
| AUD-05 | OpenGL context recreation | Manually validated |
| AUD-06 | Graphical initialization diagnostics | Resolved |
| AUD-07 | Import and presentation error separation | Resolved |
| AUD-08 | Graphical camera state validation | Resolved |
| AUD-09 | Duplicate GPU matrix conversion | Resolved |
| AUD-10 | Coplanar reference rendering artifacts | Deferred |
| AUD-11 | Fixed world-space illumination | Deferred |
| AUD-12 | Initial information panel limitations | Deferred |
| AUD-13 | Continuous integration | Resolved |
| AUD-14 | README and usage documentation | Resolved |
| AUD-15 | Release version synchronization | Resolved |
| AUD-16 | Executable distribution | Package prepared and statically inspected |
| AUD-17 | Software licensing and redistribution | MIT adopted; Qt source archives and notices included |

### Deferred Technical Improvements

AUD-10 will be considered during build plate
and object placement development.

AUD-11 will be considered during subsequent
rendering and object manipulation development.

AUD-12 will be addressed through the incremental
implementation of modular application workspaces.

AUD-02 represents an explicit project decision:
geometry complexity must not be restricted by
arbitrary application-level limits.

### Release Requirements

Clean compilation, continuous integration and
headless sanitizer validation have been completed.

The README has been updated and the project is
licensed under the MIT License. The CMake project
version is synchronized with the v0.2.0 milestone.

The Windows x64 portable distribution uses a Release
build and dynamically linked Qt 6.8.3 libraries.
The package contains QtBase and QtSvg source archives,
license texts and third-party attribution files.
The corrected archive was inspected for integrity
and dependency completeness without executing its
Windows binary in the inspection environment.

The Microsoft Visual C++ Redistributable is an
external prerequisite. Desktop OpenGL 3.3 Core or
later is required. The executable is unsigned.

The first distribution is a development pre-release.
Independent testing on a clean Windows installation
and independent verification of the exact Qt build
configuration remain outside the completed audit.
The package review is not a legal compliance certification.

The audit added seventeen automated regression
cases without removing existing tests.

The cumulative automated test count increased
from 587 to 604 across thirteen executables.

Static source review and local regression testing
do not establish the absence of all memory,
numerical or graphical defects.

## 14. Open Technical Decisions

The following decisions will be evaluated in
future development phases:

- Target printing technology.
- Geometric tolerance policies.
- Additional mathematical libraries.
- Structural optimization models.
- Printer export formats.
- Third-party dependency licensing and redistribution.