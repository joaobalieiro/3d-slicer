#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <stdexcept>

#include "geometry/MeshPrimitives.hpp"
#include "geometry/MeshGeometry.hpp"
#include "geometry/MeshTopology.hpp"

using slicer::geometry::Mesh;
using slicer::geometry::VertexIndex;

using slicer::geometry::makeCube;
using slicer::geometry::faceNormalVector;
using slicer::geometry::faceUnitNormal;
using slicer::geometry::faceArea;
using slicer::geometry::surfaceArea;
using slicer::geometry::boundingBox;
using slicer::geometry::countDegenerateFaces;
using slicer::geometry::analyzeTopology;
using slicer::geometry::adjacentFaces;

using slicer::math::Vector3;
using slicer::math::dot;
using slicer::math::norm;

// Absolute tolerances for the reference test geometries.
constexpr double POSITION_EPSILON_MM = 1e-9;
constexpr double AREA_EPSILON_MM2 = 1e-9;
constexpr double NORMAL_EPSILON = 1e-9;

bool matchesScalar(
    double result,
    double expected,
    double tolerance
)
{
    return std::isfinite(result) &&
           std::abs(result - expected) <= tolerance;
}

bool matchesVector(
    const Vector3& result,
    const Vector3& expected,
    double tolerance
)
{
    return
        matchesScalar(result.x, expected.x, tolerance) &&
        matchesScalar(result.y, expected.y, tolerance) &&
        matchesScalar(result.z, expected.z, tolerance);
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

/**
 * @brief Validates primitive mesh construction.
 *
 * Uses independent geometric and topological reference
 * properties of a closed, outward-oriented cube.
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

    constexpr double SIDE_LENGTH_MM = 20.0;

    const Mesh cube = makeCube(SIDE_LENGTH_MM);

    // =========================================================
    // MESH STRUCTURE
    // =========================================================

    record(
        "Cube has eight vertices",
        cube.vertexCount() == 8
    );

    record(
        "Cube has twelve triangular faces",
        cube.faceCount() == 12
    );

    const std::array<Vector3, 8> expectedVertices{{
        {-10, -10, -10},
        { 10, -10, -10},
        { 10,  10, -10},
        {-10,  10, -10},
        {-10, -10,  10},
        { 10, -10,  10},
        { 10,  10,  10},
        {-10,  10,  10}
    }};

    bool validVertices =
        cube.vertexCount() == expectedVertices.size();

    if (validVertices)
    {
        for (
            std::size_t i = 0;
            i < expectedVertices.size();
            ++i
        )
        {
            validVertices =
                validVertices &&
                matchesVector(
                    cube.vertices()[i],
                    expectedVertices[i],
                    POSITION_EPSILON_MM
                );
        }
    }

    record(
        "Cube vertex positions",
        validVertices
    );

    const std::array<
        std::array<VertexIndex, 3>,
        12
    > expectedFaces{{
        {0, 2, 1},
        {0, 3, 2},
        {4, 5, 6},
        {4, 6, 7},
        {0, 1, 5},
        {0, 5, 4},
        {1, 2, 6},
        {1, 6, 5},
        {2, 3, 7},
        {2, 7, 6},
        {3, 0, 4},
        {3, 4, 7}
    }};

    bool validFaces =
        cube.faceCount() == expectedFaces.size();

    if (validFaces)
    {
        for (
            std::size_t i = 0;
            i < expectedFaces.size();
            ++i
        )
        {
            validFaces =
                validFaces &&
                cube.faces()[i].indices == expectedFaces[i];
        }
    }

    record(
        "Cube indexed face representation",
        validFaces
    );

    // =========================================================
    // BOUNDING BOX
    // =========================================================

    const auto box = boundingBox(cube);

    record(
        "Cube bounding box limits",
        box.has_value() &&
        matchesVector(
            box->minimum,
            {-10, -10, -10},
            POSITION_EPSILON_MM
        ) &&
        matchesVector(
            box->maximum,
            {10, 10, 10},
            POSITION_EPSILON_MM
        )
    );

    record(
        "Cube is centered at the origin",
        box.has_value() &&
        matchesVector(
            box->center(),
            {0, 0, 0},
            POSITION_EPSILON_MM
        )
    );

    record(
        "Cube bounding box dimensions",
        box.has_value() &&
        matchesVector(
            box->dimensions(),
            {20, 20, 20},
            POSITION_EPSILON_MM
        )
    );

    // =========================================================
    // GEOMETRIC PROPERTIES
    // =========================================================

    bool validFaceAreas = cube.faceCount() == 12;

    bool validUnitNormals = cube.faceCount() == 12;

    bool outwardNormals = cube.faceCount() == 12;

    bool validRawNormalMagnitudes = cube.faceCount() == 12;

    const std::array<Vector3, 6> expectedNormals{{
        { 0,  0, -1},
        { 0,  0,  1},
        { 0, -1,  0},
        { 1,  0,  0},
        { 0,  1,  0},
        {-1,  0,  0}
    }};

    if (cube.faceCount() == 12)
    {
        for (
            std::size_t i = 0;
            i < cube.faceCount();
            ++i
        )
        {
            validFaceAreas =
                validFaceAreas &&
                matchesScalar(
                    faceArea(cube, i),
                    200.0,
                    AREA_EPSILON_MM2
                );

            const auto unitNormal =
                faceUnitNormal(cube, i);

            // Each pair of triangles belongs to one cube side.
            validUnitNormals =
                validUnitNormals &&
                unitNormal.has_value() &&
                matchesVector(
                    *unitNormal,
                    expectedNormals[i / 2],
                    NORMAL_EPSILON
                ) &&
                matchesScalar(
                    norm(*unitNormal),
                    1.0,
                    NORMAL_EPSILON
                );

            const auto& face = cube.faces()[i];

            const auto& point =
                cube.vertices()[face.indices[0]];

            // For a centered convex cube, the signed distance
            // from its center to each outward face is +L/2.
            outwardNormals =
                outwardNormals &&
                unitNormal.has_value() &&
                matchesScalar(
                    dot(*unitNormal, point),
                    10.0,
                    POSITION_EPSILON_MM
                );

            validRawNormalMagnitudes =
                validRawNormalMagnitudes &&
                matchesScalar(
                    norm(faceNormalVector(cube, i)),
                    400.0,
                    AREA_EPSILON_MM2
                );
        }
    }

    record(
        "All cube triangles have the expected area",
        validFaceAreas
    );

    record(
        "Cube total surface area",
        matchesScalar(
            surfaceArea(cube),
            2400.0,
            AREA_EPSILON_MM2
        )
    );

    record(
        "Cube has no geometrically degenerate faces",
        countDegenerateFaces(cube, 0.0) == 0
    );

    record(
        "All cube face unit normals",
        validUnitNormals
    );

    record(
        "All cube normals point outward",
        outwardNormals
    );

    record(
        "Cube raw normal magnitudes",
        validRawNormalMagnitudes
    );

    // =========================================================
    // TOPOLOGICAL PROPERTIES
    // =========================================================

    const auto topology = analyzeTopology(cube);

    record(
        "Triangulated cube has eighteen unique edges",
        topology.edges.size() == 18
    );

    record(
        "Cube has no boundary edges",
        topology.boundaryEdgeCount == 0
    );

    record(
        "All cube edges have exactly two incident faces",
        topology.twoFaceEdgeCount == 18
    );

    record(
        "Cube has no non-manifold edges",
        topology.nonManifoldEdgeCount == 0
    );

    record(
        "Cube has consistent face winding",
        topology.inconsistentWindingEdgeCount == 0
    );

    bool oneConnectedComponent =
        topology.componentCount == 1 &&
        topology.analyzedFaceCount == 12 &&
        topology.skippedRepeatedIndexFaceCount == 0 &&
        topology.faceComponents.size() == 12;

    for (const auto& component : topology.faceComponents)
    {
        oneConnectedComponent =
            oneConnectedComponent &&
            component.has_value() &&
            *component == 0;
    }

    record(
        "All cube faces belong to one component",
        oneConnectedComponent
    );

    // Rearrange V - E + F = 2 to avoid unsigned subtraction.
    record(
        "Cube Euler characteristic equals two",
        cube.vertexCount() + cube.faceCount() ==
            topology.edges.size() + 2
    );

    bool validAdjacency =
        topology.faceEdges.size() == cube.faceCount() &&
        cube.faceCount() == 12;

    if (validAdjacency)
    {
        for (
            std::size_t i = 0;
            i < cube.faceCount();
            ++i
        )
        {
            const auto neighbors =
                adjacentFaces(topology, i);

            validAdjacency =
                validAdjacency &&
                neighbors.size() == 3;

            for (const auto neighbor : neighbors)
            {
                if (neighbor >= cube.faceCount() ||
                    neighbor == i)
                {
                    validAdjacency = false;
                    continue;
                }

                const auto reverseNeighbors =
                    adjacentFaces(topology, neighbor);

                validAdjacency =
                    validAdjacency &&
                    std::find(
                        reverseNeighbors.begin(),
                        reverseNeighbors.end(),
                        i
                    ) != reverseNeighbors.end();
            }
        }
    }

    record(
        "Each cube triangle has three symmetric neighbors",
        validAdjacency
    );

    // =========================================================
    // VARIABLE SIDE LENGTH
    // =========================================================

    const Mesh smallerCube = makeCube(7.5);

    const auto smallerBox =
        boundingBox(smallerCube);

    record(
        "Cube construction with fractional side length",
        smallerCube.vertexCount() == 8 &&
        smallerCube.faceCount() == 12 &&
        smallerBox.has_value() &&
        matchesVector(
            smallerBox->dimensions(),
            {7.5, 7.5, 7.5},
            POSITION_EPSILON_MM
        ) &&
        matchesScalar(
            surfaceArea(smallerCube),
            337.5,
            AREA_EPSILON_MM2
        )
    );

    // =========================================================
    // INVALID DIMENSIONS
    // =========================================================

    const double nan =
        std::numeric_limits<double>::quiet_NaN();

    const double infinity =
        std::numeric_limits<double>::infinity();

    const double smallest =
        std::numeric_limits<double>::denorm_min();

    record(
        "Reject zero cube side length",
        throwsAs<std::invalid_argument>([]()
        {
            makeCube(0.0);
        })
    );

    record(
        "Reject negative cube side length",
        throwsAs<std::invalid_argument>([]()
        {
            makeCube(-10.0);
        })
    );

    record(
        "Reject NaN cube side length",
        throwsAs<std::invalid_argument>([&]()
        {
            makeCube(nan);
        })
    );

    record(
        "Reject positive infinite cube side length",
        throwsAs<std::invalid_argument>([&]()
        {
            makeCube(infinity);
        })
    );

    record(
        "Reject negative infinite cube side length",
        throwsAs<std::invalid_argument>([&]()
        {
            makeCube(-infinity);
        })
    );

    record(
        "Reject unrepresentable cube half-side length",
        throwsAs<std::underflow_error>([&]()
        {
            makeCube(smallest);
        })
    );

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