#include <array>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <optional>
#include <stdexcept>

#include "geometry/MeshGeometry.hpp"

using slicer::geometry::Mesh;
using slicer::geometry::VertexIndex;
using slicer::geometry::faceNormalVector;
using slicer::geometry::faceUnitNormal;

using slicer::math::Vector3;
using slicer::math::dot;
using slicer::math::norm;

// Absolute tolerances for the current small-scale tests.
// Raw normal components have units of mm^2.
// Unit normal components are dimensionless.
constexpr double RAW_NORMAL_EPSILON = 1e-9;
constexpr double UNIT_NORMAL_EPSILON = 1e-9;

bool matchesVector(
    const Vector3& result,
    const Vector3& expected,
    double tolerance
)
{
    return
        std::abs(result.x - expected.x) <= tolerance &&
        std::abs(result.y - expected.y) <= tolerance &&
        std::abs(result.z - expected.z) <= tolerance;
}

bool matchesUnitNormal(
    const std::optional<Vector3>& result,
    const Vector3& expected
)
{
    return result.has_value() &&
           matchesVector(
               *result,
               expected,
               UNIT_NORMAL_EPSILON
           ) &&
           std::abs(norm(*result) - 1.0) <=
               UNIT_NORMAL_EPSILON;
}

template<typename Exception, typename Callable>
bool throwsAs(Callable operation)
{
    try
    {
        operation();
    }
    catch (const Exception&)
    {
        return true;
    }
    catch (...)
    {
        return false;
    }

    return false;
}

Mesh makeTriangle(
    const Vector3& a,
    const Vector3& b,
    const Vector3& c
)
{
    Mesh mesh;

    const auto i = mesh.addVertex(a);
    const auto j = mesh.addVertex(b);
    const auto k = mesh.addVertex(c);

    mesh.addFace(i, j, k);

    return mesh;
}

/**
 * @brief Validates geometric operations on indexed meshes.
 */
int main()
{
    int total = 0;
    int failures = 0;

    const auto record = [&](const char* name, bool passed)
    {
        ++total;
        failures += !passed;

        auto& output = passed ? std::cout : std::cerr;

        output << (passed ? "[PASS] " : "[FAIL] ")
               << name << '\n';
    };

    // =========================================================
    // FACE NORMALS AND WINDING
    // =========================================================

    Mesh mesh = makeTriangle(
        {0, 0, 0},
        {4, 0, 0},
        {0, 3, 0}
    );

    mesh.addFace(0, 2, 1);

    record(
        "Standard face normal vector",
        matchesVector(
            faceNormalVector(mesh, 0),
            {0, 0, 12},
            RAW_NORMAL_EPSILON
        )
    );

    record(
        "Standard unit face normal",
        matchesUnitNormal(
            faceUnitNormal(mesh, 0),
            {0, 0, 1}
        )
    );

    record(
        "Reversed face normal vector",
        matchesVector(
            faceNormalVector(mesh, 1),
            {0, 0, -12},
            RAW_NORMAL_EPSILON
        )
    );

    record(
        "Reversed unit face normal",
        matchesUnitNormal(
            faceUnitNormal(mesh, 1),
            {0, 0, -1}
        )
    );

    // Translation must not change the normal.
    const Mesh translated = makeTriangle(
        {10, 20, 30},
        {14, 20, 30},
        {10, 23, 30}
    );

    record(
        "Translation invariance of normal vector",
        matchesVector(
            faceNormalVector(translated, 0),
            {0, 0, 12},
            RAW_NORMAL_EPSILON
        )
    );

    record(
        "Translation invariance of unit normal",
        matchesUnitNormal(
            faceUnitNormal(translated, 0),
            {0, 0, 1}
        )
    );

    const Mesh inclined = makeTriangle(
        {0, 0, 0},
        {1, 0, 1},
        {0, 2, 1}
    );

    record(
        "Inclined face normal vector",
        matchesVector(
            faceNormalVector(inclined, 0),
            {-2, -1, 2},
            RAW_NORMAL_EPSILON
        )
    );

    record(
        "Inclined unit face normal",
        matchesUnitNormal(
            faceUnitNormal(inclined, 0),
            {-2.0 / 3.0, -1.0 / 3.0, 2.0 / 3.0}
        )
    );

    const auto inclinedNormal =
        faceUnitNormal(inclined, 0);

    // The dot products with the edges have units of mm.
    constexpr double ORTHOGONALITY_EPSILON_MM = 1e-9;

    record(
        "Face normal orthogonality",
        inclinedNormal.has_value() &&
        std::abs(dot(*inclinedNormal, {1, 0, 1})) <=
            ORTHOGONALITY_EPSILON_MM &&
        std::abs(dot(*inclinedNormal, {0, 2, 1})) <=
            ORTHOGONALITY_EPSILON_MM
    );

    // =========================================================
    // DEGENERATE FACES
    // =========================================================

    Mesh repeatedIndices = makeTriangle(
        {0, 0, 0},
        {1, 0, 0},
        {0, 1, 0}
    );

    repeatedIndices.addFace(0, 0, 1);

    record(
        "Repeated indices produce zero normal",
        matchesVector(
            faceNormalVector(repeatedIndices, 1),
            {0, 0, 0},
            RAW_NORMAL_EPSILON
        )
    );

    record(
        "Reject unit normal for repeated indices",
        !faceUnitNormal(repeatedIndices, 1).has_value()
    );

    const Mesh collinear = makeTriangle(
        {0, 0, 0},
        {1, 1, 1},
        {2, 2, 2}
    );

    record(
        "Collinear triangle produces zero normal",
        matchesVector(
            faceNormalVector(collinear, 0),
            {0, 0, 0},
            RAW_NORMAL_EPSILON
        )
    );

    record(
        "Reject unit normal for collinear triangle",
        !faceUnitNormal(collinear, 0).has_value()
    );

    const Mesh duplicatePositions = makeTriangle(
        {0, 0, 0},
        {0, 0, 0},
        {1, 0, 0}
    );

    record(
        "Duplicate positions produce zero normal",
        matchesVector(
            faceNormalVector(duplicatePositions, 0),
            {0, 0, 0},
            RAW_NORMAL_EPSILON
        )
    );

    record(
        "Reject unit normal for duplicate positions",
        !faceUnitNormal(duplicatePositions, 0).has_value()
    );

    // =========================================================
    // SMALL TRIANGLES
    // =========================================================

    // No implicit geometric tolerance should reject a
    // nonzero and representable cross product.
    const Mesh smallTriangle = makeTriangle(
        {0, 0, 0},
        {1e-100, 0, 0},
        {0, 1e-100, 0}
    );

    record(
        "Unit normal of small non-degenerate triangle",
        matchesUnitNormal(
            faceUnitNormal(smallTriangle, 0),
            {0, 0, 1}
        )
    );

    // =========================================================
    // INVALID FACE ACCESS AND NUMERICAL OVERFLOW
    // =========================================================

    record(
        "Reject invalid face index for normal vector",
        throwsAs<std::out_of_range>([&]()
        {
            faceNormalVector(mesh, mesh.faceCount());
        })
    );

    record(
        "Reject invalid face index for unit normal",
        throwsAs<std::out_of_range>([&]()
        {
            faceUnitNormal(mesh, mesh.faceCount());
        })
    );

    const Mesh emptyMesh;

    record(
        "Reject normal calculation for empty mesh",
        throwsAs<std::out_of_range>([&]()
        {
            faceNormalVector(emptyMesh, 0);
        })
    );

    const double largest =
        std::numeric_limits<double>::max();

    const Mesh overflowingEdge = makeTriangle(
        {-largest, 0, 0},
        {largest, 0, 0},
        {0, 1, 0}
    );

    record(
        "Reject overflowing face edge",
        throwsAs<std::overflow_error>([&]()
        {
            faceNormalVector(overflowingEdge, 0);
        })
    );

    const Mesh overflowingCross = makeTriangle(
        {0, 0, 0},
        {1e200, 0, 0},
        {0, 1e200, 0}
    );

    record(
        "Reject overflowing face cross product",
        throwsAs<std::overflow_error>([&]()
        {
            faceNormalVector(overflowingCross, 0);
        })
    );

    // =========================================================
    // MESH PRESERVATION
    // =========================================================

    record(
        "Preserve original mesh after normal calculations",
        mesh.vertexCount() == 3 &&
        mesh.faceCount() == 2 &&
        matchesVector(
            mesh.vertices()[0],
            {0, 0, 0},
            0.0
        ) &&
        matchesVector(
            mesh.vertices()[1],
            {4, 0, 0},
            0.0
        ) &&
        matchesVector(
            mesh.vertices()[2],
            {0, 3, 0},
            0.0
        ) &&
        mesh.faces()[0].indices ==
            std::array<VertexIndex, 3>{0, 1, 2} &&
        mesh.faces()[1].indices ==
            std::array<VertexIndex, 3>{0, 2, 1}
    );

    // =========================================================
    // FACE AND SURFACE AREAS
    // =========================================================

    using slicer::geometry::faceArea;
    using slicer::geometry::surfaceArea;
    using slicer::geometry::boundingBox;
    using slicer::geometry::isFaceDegenerate;
    using slicer::geometry::countDegenerateFaces;

    constexpr double AREA_EPSILON_MM2 = 1e-9;
    constexpr double POSITION_EPSILON_MM = 1e-9;

    const auto matchesArea = [](
        double result,
        double expected,
        double tolerance = 1e-9
    )
    {
        return std::isfinite(result) &&
               std::abs(result - expected) <= tolerance;
    };

    record(
        "Standard triangle area",
        matchesArea(faceArea(mesh, 0), 6.0)
    );

    record(
        "Area invariance under reversed winding",
        matchesArea(faceArea(mesh, 1), 6.0)
    );

    record(
        "Inclined triangle area",
        matchesArea(faceArea(inclined, 0), 1.5)
    );

    record(
        "Translation invariance of triangle area",
        matchesArea(faceArea(translated, 0), 6.0)
    );

    record(
        "Degenerate triangle area",
        matchesArea(faceArea(collinear, 0), 0.0, 0.0)
    );

    record(
        "Small non-degenerate triangle area",
        matchesArea(
            faceArea(smallTriangle, 0),
            5e-201,
            5e-213
        )
    );

    record(
        "Reject invalid face index for area",
        throwsAs<std::out_of_range>([&]()
        {
            faceArea(mesh, mesh.faceCount());
        })
    );

    record(
        "Reject overflowing normal during area calculation",
        throwsAs<std::overflow_error>([&]()
        {
            faceArea(overflowingCross, 0);
        })
    );

    const Mesh largeAreaMesh = makeTriangle(
        {0, 0, 0},
        {1e154, 0, 0},
        {0, 1.4e154, 1.4e154}
    );

    record(
        "Representable area with overflowing full normal magnitude",
        matchesArea(
            faceArea(largeAreaMesh, 0),
            7e307 * std::sqrt(2.0),
            1e296
        )
    );

    Mesh square;

    square.addVertex({0, 0, 0});
    square.addVertex({1, 0, 0});
    square.addVertex({1, 1, 0});
    square.addVertex({0, 1, 0});

    square.addFace(0, 1, 2);
    square.addFace(0, 2, 3);

    record(
        "Surface area of indexed square",
        matchesArea(
            surfaceArea(square),
            1.0,
            AREA_EPSILON_MM2
        )
    );

    record(
        "Count overlapping faces separately",
        matchesArea(surfaceArea(mesh), 12.0)
    );

    record(
        "Surface area of empty mesh",
        matchesArea(surfaceArea(emptyMesh), 0.0, 0.0)
    );

    Mesh vertexOnly;

    vertexOnly.addVertex({5, 7, -3});

    record(
        "Surface area of mesh without faces",
        matchesArea(surfaceArea(vertexOnly), 0.0, 0.0)
    );

    Mesh compensatedMesh = makeTriangle(
        {0, 0, 0},
        {2e8, 0, 0},
        {0, 1e8, 0}
    );

    const auto smallB =
        compensatedMesh.addVertex({2, 0, 0});

    const auto smallC =
        compensatedMesh.addVertex({0, 1, 0});

    // Each additional triangle contributes exactly 1 mm^2.
    for (int i = 0; i < 4; ++i)
    {
        compensatedMesh.addFace(0, smallB, smallC);
    }

    record(
        "Compensated surface area accumulation",
        matchesArea(
            surfaceArea(compensatedMesh),
            1e16 + 4.0,
            0.0
        )
    );

    Mesh overflowingSurface = largeAreaMesh;

    overflowingSurface.addFace(0, 1, 2);

    record(
        "Reject overflowing total surface area",
        throwsAs<std::overflow_error>([&]()
        {
            surfaceArea(overflowingSurface);
        })
    );

    // =========================================================
    // AXIS-ALIGNED BOUNDING BOX
    // =========================================================

    record(
        "Empty mesh has no bounding box",
        !boundingBox(emptyMesh).has_value()
    );

    const auto pointBox = boundingBox(vertexOnly);

    record(
        "Single vertex bounding box",
        pointBox.has_value() &&
        matchesVector(
            pointBox->minimum,
            {5, 7, -3},
            POSITION_EPSILON_MM
        ) &&
        matchesVector(
            pointBox->maximum,
            {5, 7, -3},
            POSITION_EPSILON_MM
        )
    );

    record(
        "Single vertex center and zero dimensions",
        pointBox.has_value() &&
        matchesVector(
            pointBox->center(),
            {5, 7, -3},
            POSITION_EPSILON_MM
        ) &&
        matchesVector(
            pointBox->dimensions(),
            {0, 0, 0},
            0.0
        )
    );

    const auto squareBox = boundingBox(square);

    record(
        "Planar square bounding box",
        squareBox.has_value() &&
        matchesVector(
            squareBox->minimum,
            {0, 0, 0},
            POSITION_EPSILON_MM
        ) &&
        matchesVector(
            squareBox->maximum,
            {1, 1, 0},
            POSITION_EPSILON_MM
        )
    );

    record(
        "Planar square center and dimensions",
        squareBox.has_value() &&
        matchesVector(
            squareBox->center(),
            {0.5, 0.5, 0},
            POSITION_EPSILON_MM
        ) &&
        matchesVector(
            squareBox->dimensions(),
            {1, 1, 0},
            POSITION_EPSILON_MM
        )
    );

    Mesh spatialMesh = makeTriangle(
        {0, 0, 0},
        {1, 0, 0},
        {0, 1, 0}
    );

    // Bounding boxes include vertices not referenced by faces.
    spatialMesh.addVertex({-4, -2, -6});
    spatialMesh.addVertex({2, 8, 4});

    const auto spatialBox = boundingBox(spatialMesh);

    record(
        "Bounding box includes unreferenced vertices",
        spatialBox.has_value() &&
        matchesVector(
            spatialBox->minimum,
            {-4, -2, -6},
            POSITION_EPSILON_MM
        ) &&
        matchesVector(
            spatialBox->maximum,
            {2, 8, 4},
            POSITION_EPSILON_MM
        )
    );

    record(
        "Three-dimensional bounding box center",
        spatialBox.has_value() &&
        matchesVector(
            spatialBox->center(),
            {-1, 3, -1},
            POSITION_EPSILON_MM
        )
    );

    record(
        "Three-dimensional bounding box dimensions",
        spatialBox.has_value() &&
        matchesVector(
            spatialBox->dimensions(),
            {6, 10, 10},
            POSITION_EPSILON_MM
        )
    );

    Mesh extremeCenterMesh;

    extremeCenterMesh.addVertex({1e308, 0, 0});
    extremeCenterMesh.addVertex({1.6e308, 0, 0});

    const auto extremeCenterBox =
        boundingBox(extremeCenterMesh);

    record(
        "Bounding box midpoint avoids overflow",
        extremeCenterBox.has_value() &&
        std::isfinite(extremeCenterBox->center().x) &&
        std::abs(
            extremeCenterBox->center().x - 1.3e308
        ) <= 1.3e296 &&
        extremeCenterBox->center().y == 0.0 &&
        extremeCenterBox->center().z == 0.0
    );

    Mesh extremeDimensionsMesh;

    extremeDimensionsMesh.addVertex({-largest, 0, 0});
    extremeDimensionsMesh.addVertex({largest, 0, 0});

    const auto extremeDimensionsBox =
        boundingBox(extremeDimensionsMesh);

    record(
        "Reject overflowing bounding box dimensions",
        extremeDimensionsBox.has_value() &&
        throwsAs<std::overflow_error>([&]()
        {
            extremeDimensionsBox->dimensions();
        })
    );

    // =========================================================
    // GEOMETRIC DEGENERACY
    // =========================================================

    record(
        "Detect repeated-index degeneracy",
        isFaceDegenerate(repeatedIndices, 1, 0.0)
    );

    record(
        "Detect collinear degeneracy",
        isFaceDegenerate(collinear, 0, 0.0)
    );

    record(
        "Detect duplicate-position degeneracy",
        isFaceDegenerate(duplicatePositions, 0, 0.0)
    );

    record(
        "Accept regular triangle",
        !isFaceDegenerate(mesh, 0, 0.0)
    );

    record(
        "Accept small triangle with zero tolerance",
        !isFaceDegenerate(smallTriangle, 0, 0.0)
    );

    record(
        "Detect small triangle with positive area tolerance",
        isFaceDegenerate(smallTriangle, 0, 1e-9)
    );

    record(
        "Area tolerance includes its boundary",
        isFaceDegenerate(mesh, 0, 6.0)
    );

    record(
        "Reject degeneracy classification below face area",
        !isFaceDegenerate(mesh, 0, 5.999)
    );

    const double invalidNanTolerance =
        std::numeric_limits<double>::quiet_NaN();

    const double invalidInfiniteTolerance =
        std::numeric_limits<double>::infinity();

    record(
        "Reject negative area tolerance",
        throwsAs<std::invalid_argument>([&]()
        {
            isFaceDegenerate(mesh, 0, -1.0);
        })
    );

    record(
        "Reject NaN area tolerance",
        throwsAs<std::invalid_argument>([&]()
        {
            isFaceDegenerate(mesh, 0, invalidNanTolerance);
        })
    );

    record(
        "Reject infinite area tolerance",
        throwsAs<std::invalid_argument>([&]()
        {
            isFaceDegenerate(mesh, 0, invalidInfiniteTolerance);
        })
    );

    record(
        "Reject invalid face index for degeneracy check",
        throwsAs<std::out_of_range>([&]()
        {
            isFaceDegenerate(mesh, mesh.faceCount(), 0.0);
        })
    );

    Mesh mixedDegeneracy = mesh;

    mixedDegeneracy.addFace(0, 0, 1);
    mixedDegeneracy.addFace(2, 2, 2);

    record(
        "Count degenerate faces without changing mesh",
        countDegenerateFaces(mixedDegeneracy, 0.0) == 2 &&
        mixedDegeneracy.vertexCount() == 3 &&
        mixedDegeneracy.faceCount() == 4
    );

    record(
        "Empty mesh has no degenerate faces",
        countDegenerateFaces(emptyMesh, 0.0) == 0
    );

    record(
        "Validate area tolerance for empty mesh",
        throwsAs<std::invalid_argument>([&]()
        {
            countDegenerateFaces(emptyMesh, -1.0);
        })
    );

    record(
        "Propagate numerical overflow during degeneracy check",
        throwsAs<std::overflow_error>([&]()
        {
            isFaceDegenerate(overflowingCross, 0, 0.0);
        })
    );

    using slicer::geometry::FaceTree;

    Mesh clustered;
    clustered.addVertex({0, 0, 0});
    clustered.addVertex({1, 0, 0});
    clustered.addVertex({0, 1, 0});
    clustered.addVertex({1000, 0, 0});
    for (int i = 0; i < 63; ++i)
    {
        clustered.addFace(0, 1, 2);
    }
    clustered.addFace(3, 3, 3);

    const FaceTree tree(clustered);
    std::array<int, 64> hits{};
    FaceTree::visit(clustered, &tree,
        [](const auto&) { return true; },
        [&](std::size_t id) { ++hits.at(id); return false; });

    bool once = true;
    for (int n : hits) once = once && n == 1;
    record("BVH preserves each ID with tied centers and an outlier", once);

    const bool found = FaceTree::visit(clustered, &tree,
        [](const auto& box) { return box.maximum.x >= 1000; },
        [](std::size_t id) { return id == 63; });
    record("BVH retains the isolated degenerate face", found);

    // =========================================================
    // TEST SUMMARY
    // =========================================================

    std::cout << "\nTotal tests: " << total << '\n';
    std::cout << "Passed: " << total - failures << '\n';
    std::cout << "Failed: " << failures << '\n';

    return failures == 0
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}