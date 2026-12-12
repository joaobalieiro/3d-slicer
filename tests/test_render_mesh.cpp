#include <algorithm>
#include <array>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <vector>

#include "render/RenderMesh.hpp"
#include "geometry/MeshPrimitives.hpp"

using slicer::geometry::Mesh;
using slicer::geometry::VertexIndex;
using slicer::geometry::makeCube;

using slicer::math::Vector3;

using slicer::render::RenderMesh;
using slicer::render::buildRenderMesh;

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
 * @brief Validates CPU-side rendering attribute preparation.
 *
 * Does not require Qt or an OpenGL context.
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
    // EMPTY GEOMETRY
    // =========================================================

    const Mesh emptyMesh;

    const auto emptyData =
        buildRenderMesh(emptyMesh);

    record(
        "Empty mesh produces no render vertices",
        emptyData.attributes.empty() &&
        emptyData.vertexCount() == 0 &&
        emptyData.skippedFaceCount == 0
    );

    Mesh vertexOnly;

    vertexOnly.addVertex({1, 2, 3});

    const auto vertexOnlyData =
        buildRenderMesh(vertexOnly);

    record(
        "Unreferenced vertices produce no render records",
        vertexOnlyData.attributes.empty() &&
        vertexOnlyData.vertexCount() == 0 &&
        vertexOnlyData.skippedFaceCount == 0
    );

    // =========================================================
    // CUBE RENDER ATTRIBUTES
    // =========================================================

    const Mesh cube = makeCube(20.0);

    const RenderMesh cubeData =
        buildRenderMesh(cube);

    record(
        "Cube produces thirty-six expanded vertices",
        cubeData.vertexCount() == 36 &&
        cubeData.attributes.size() == 216 &&
        cubeData.skippedFaceCount == 0
    );

    const std::array<float, 18> expectedFirstFace{
        -10, -10, -10, 0, 0, -1,
         10,  10, -10, 0, 0, -1,
         10, -10, -10, 0, 0, -1
    };

    record(
        "Interleaved position and normal attribute layout",
        cubeData.attributes.size() >=
            expectedFirstFace.size() &&
        std::equal(
            expectedFirstFace.begin(),
            expectedFirstFace.end(),
            cubeData.attributes.begin()
        )
    );

    bool validPositions =
        cubeData.attributes.size() == 216;

    if (validPositions)
    {
        for (
            std::size_t faceIndex = 0;
            faceIndex < cube.faceCount();
            ++faceIndex
        )
        {
            const auto& face =
                cube.faces()[faceIndex];

            for (
                std::size_t corner = 0;
                corner < 3;
                ++corner
            )
            {
                const auto& position =
                    cube.vertices()[face.indices[corner]];

                const std::size_t offset =
                    (faceIndex * 3 + corner) * 6;

                validPositions =
                    validPositions &&
                    cubeData.attributes[offset] ==
                        static_cast<float>(position.x) &&
                    cubeData.attributes[offset + 1] ==
                        static_cast<float>(position.y) &&
                    cubeData.attributes[offset + 2] ==
                        static_cast<float>(position.z);
            }
        }
    }

    record(
        "Expanded positions preserve original face winding",
        validPositions
    );

    // =========================================================
    // FLAT-SHADED NORMALS
    // =========================================================

    const std::array<Vector3, 6> expectedNormals{{
        { 0,  0, -1},
        { 0,  0,  1},
        { 0, -1,  0},
        { 1,  0,  0},
        { 0,  1,  0},
        {-1,  0,  0}
    }};

    bool validNormals =
        cubeData.attributes.size() == 216;

    if (validNormals)
    {
        for (
            std::size_t faceIndex = 0;
            faceIndex < cube.faceCount();
            ++faceIndex
        )
        {
            const auto& expected =
                expectedNormals[faceIndex / 2];

            for (
                std::size_t corner = 0;
                corner < 3;
                ++corner
            )
            {
                const std::size_t offset =
                    (faceIndex * 3 + corner) * 6 + 3;

                validNormals =
                    validNormals &&
                    cubeData.attributes[offset] ==
                        static_cast<float>(expected.x) &&
                    cubeData.attributes[offset + 1] ==
                        static_cast<float>(expected.y) &&
                    cubeData.attributes[offset + 2] ==
                        static_cast<float>(expected.z);
            }
        }
    }

    record(
        "All expanded cube normals match their faces",
        validNormals
    );

    Mesh triangle;

    triangle.addVertex({0, 0, 0});
    triangle.addVertex({1, 0, 0});
    triangle.addVertex({0, 1, 0});

    triangle.addFace(0, 1, 2);

    Mesh reversedMesh = triangle;

    reversedMesh.addFace(0, 2, 1);

    const auto reversedData =
        buildRenderMesh(reversedMesh);

    record(
        "Reversed winding reverses graphical normals",
        reversedData.vertexCount() == 6 &&
        reversedData.attributes[5] == 1.0f &&
        reversedData.attributes[11] == 1.0f &&
        reversedData.attributes[17] == 1.0f &&
        reversedData.attributes[23] == -1.0f &&
        reversedData.attributes[29] == -1.0f &&
        reversedData.attributes[35] == -1.0f
    );

    // =========================================================
    // DEGENERATE FACES
    // =========================================================

    Mesh mixedMesh = triangle;

    const auto collinearVertex =
        mixedMesh.addVertex({2, 0, 0});

    mixedMesh.addFace(0, 0, 1);
    mixedMesh.addFace(0, 1, collinearVertex);

    const auto mixedData =
        buildRenderMesh(mixedMesh);

    record(
        "Skip repeated-index and collinear faces",
        mixedData.vertexCount() == 3 &&
        mixedData.skippedFaceCount == 2 &&
        mixedData.attributes ==
            buildRenderMesh(triangle).attributes
    );

    Mesh onlyDegenerate;

    onlyDegenerate.addVertex({0, 0, 0});

    onlyDegenerate.addFace(0, 0, 0);

    const auto degenerateData =
        buildRenderMesh(onlyDegenerate);

    record(
        "Fully degenerate mesh produces no render vertices",
        degenerateData.vertexCount() == 0 &&
        degenerateData.attributes.empty() &&
        degenerateData.skippedFaceCount == 1
    );

    // =========================================================
    // NUMERICAL RANGE
    // =========================================================

    Mesh excessivePosition;

    excessivePosition.addVertex({1e40, 0, 0});
    excessivePosition.addVertex({0, 1, 0});
    excessivePosition.addVertex({0, 0, 1});

    excessivePosition.addFace(0, 1, 2);

    record(
        "Reject positions exceeding float range",
        throwsAs<std::overflow_error>([&]()
        {
            buildRenderMesh(excessivePosition);
        })
    );

    Mesh overflowingNormal;

    overflowingNormal.addVertex({0, 0, 0});
    overflowingNormal.addVertex({1e200, 0, 0});
    overflowingNormal.addVertex({0, 1e200, 0});

    overflowingNormal.addFace(0, 1, 2);

    record(
        "Propagate geometric overflow during conversion",
        throwsAs<std::overflow_error>([&]()
        {
            buildRenderMesh(overflowingNormal);
        })
    );

    // =========================================================
    // ORIGINAL MESH PRESERVATION
    // =========================================================

    record(
        "Render preparation preserves original geometry",
        cube.vertexCount() == 8 &&
        cube.faceCount() == 12 &&
        cube.faces()[0].indices ==
            std::array<VertexIndex, 3>{0, 2, 1} &&
        cube.vertices()[0].x == -10.0 &&
        cube.vertices()[0].y == -10.0 &&
        cube.vertices()[0].z == -10.0 &&
        mixedMesh.faceCount() == 3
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