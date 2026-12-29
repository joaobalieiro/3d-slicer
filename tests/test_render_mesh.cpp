#include <algorithm>
#include <array>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

#include "render/RenderMesh.hpp"
#include "render/GpuMatrix.hpp"
#include "render/SceneMatrices.hpp"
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
    // GPU PRECISION REGRESSION TESTS
    // =========================================================

    const auto makePrecisionTriangle = [](
        const Vector3& a,
        const Vector3& b,
        const Vector3& c
    )
    {
        Mesh mesh;

        mesh.addVertex(a);
        mesh.addVertex(b);
        mesh.addVertex(c);

        mesh.addFace(0, 1, 2);

        return mesh;
    };

    const auto collapsed = makePrecisionTriangle(
        {1e8, 0, 0},
        {1e8 + 1, 0, 0},
        {1e8, 1, 0}
    );

    record(
        "Reject coincident positions after float conversion",
        throwsAs<std::range_error>([&]()
        {
            buildRenderMesh(collapsed);
        }) &&
        collapsed.vertices()[1].x == 1e8 + 1 &&
        collapsed.faceCount() == 1
    );

    const auto collinear = makePrecisionTriangle(
        {1e8, 0, 0},
        {1e8 + 8, 1, 0},
        {1e8 + 17, 2, 0}
    );

    record(
        "Reject collinearity introduced by float conversion",
        throwsAs<std::range_error>([&]()
        {
            buildRenderMesh(collinear);
        })
    );

    const auto reversedPrecision = makePrecisionTriangle(
        {1e8, 0, 0},
        {1e8 + 13, 1, 0},
        {1e8 + 27, 2, 0}
    );

    record(
        "Reject orientation reversal introduced by float conversion",
        throwsAs<std::range_error>([&]()
        {
            buildRenderMesh(reversedPrecision);
        })
    );

    const auto underflowTriangle = makePrecisionTriangle(
        {0, 0, 0},
        {1e-50, 0, 0},
        {0, 1e-50, 0}
    );

    record(
        "Reject triangle collapse caused by float underflow",
        throwsAs<std::range_error>([&]()
        {
            buildRenderMesh(underflowTriangle);
        })
    );

    const auto validTranslated = makePrecisionTriangle(
        {1e8, 0, 0},
        {1e8 + 16, 0, 0},
        {1e8, 16, 0}
    );

    const auto translatedData =
        buildRenderMesh(validTranslated);

    record(
        "Preserve valid translated triangle",
        translatedData.vertexCount() == 3 &&
        translatedData.skippedFaceCount == 0 &&
        translatedData.attributes[6] ==
            static_cast<float>(1e8 + 16) &&
        translatedData.attributes[5] == 1.0f
    );

    // =========================================================
    // GRAPHICS API CAPACITY REGRESSION TESTS
    // =========================================================

    const auto exactCapacityData = buildRenderMesh(
        triangle,
        RenderMesh::bytesPerTriangle,
        3
    );

    record(
        "Accept exact graphics buffer capacity",
        exactCapacityData.vertexCount() == 3 &&
        exactCapacityData.attributes.size() ==
            RenderMesh::componentsPerTriangle
    );

    record(
        "Reject insufficient graphics byte capacity",
        throwsAs<std::length_error>([&]()
        {
            buildRenderMesh(
                triangle,
                RenderMesh::bytesPerTriangle - 1,
                3
            );
        })
    );

    record(
        "Reject insufficient graphics vertex capacity",
        throwsAs<std::length_error>([&]()
        {
            buildRenderMesh(
                triangle,
                RenderMesh::bytesPerTriangle,
                2
            );
        })
    );

    const auto zeroCapacityData =
        buildRenderMesh(emptyMesh, 0, 0);

    record(
        "Accept empty mesh with zero graphics capacity",
        zeroCapacityData.attributes.empty() &&
        zeroCapacityData.vertexCount() == 0
    );

    // Only renderable faces consume graphics capacity.
    // Degenerate source faces must not cause rejection.
    const auto mixedCapacityData = buildRenderMesh(
        mixedMesh,
        RenderMesh::bytesPerTriangle,
        3
    );

    record(
        "Exclude degenerate faces from required capacity",
        mixedCapacityData.vertexCount() == 3 &&
        mixedCapacityData.skippedFaceCount == 2 &&
        mixedCapacityData.attributes == mixedData.attributes
    );

    const auto degenerateCapacityData =
        buildRenderMesh(onlyDegenerate, 0, 0);

    record(
        "Accept fully degenerate mesh with zero capacity",
        degenerateCapacityData.attributes.empty() &&
        degenerateCapacityData.vertexCount() == 0 &&
        degenerateCapacityData.skippedFaceCount == 1
    );

    // =========================================================
    // INDEXED MODEL UPLOAD
    // =========================================================

    using slicer::render::buildIndexedRenderMesh;
    using slicer::render::drawBatchSize;

    const auto indexed = buildIndexedRenderMesh(cube);
    record("Cube shares eight positions across twelve flat triangles",
           indexed.positions.size() == 8 && indexed.triangles.size() == 12 &&
           indexed.normals.size() == 12 && indexed.vertexCount() == 36 &&
           indexed.byteCount() == 384 && indexed.skippedFaceCount == 0);

    // Expand only in the test. Check all attributes in draw order.
    const auto matchesExpanded = [](const Mesh& mesh)
    {
        const auto flat = buildRenderMesh(mesh);
        const auto data = buildIndexedRenderMesh(mesh);
        if (data.vertexCount() != flat.vertexCount() ||
            data.normals.size() != data.triangles.size() ||
            data.skippedFaceCount != flat.skippedFaceCount) return false;

        std::size_t cursor = 0;
        for (std::size_t i = 0; i < data.triangles.size(); ++i)
        {
            for (auto index : data.triangles[i])
            {
                if (index >= data.positions.size()) return false;
                for (auto value : data.positions[index])
                    if (flat.attributes.at(cursor++) != value) return false;
                for (auto value : data.normals[i])
                    if (flat.attributes.at(cursor++) != value) return false;
            }
        }
        return cursor == flat.attributes.size();
    };
    record("Indexed faces preserve every cube position and normal", matchesExpanded(cube));
    record("Sharing positions preserves opposite flat normals", matchesExpanded(reversedMesh));
    record("Preserve valid translated and non-exact positions",
           matchesExpanded(validTranslated) && matchesExpanded(makePrecisionTriangle(
               {0.131, 1.12, 0}, {1.27, 0.13, 0.27}, {2.0, 0.75, 0.37})));

    const auto mixed = buildIndexedRenderMesh(mixedMesh);
    record("Skip degenerate faces without storing their unused positions",
           matchesExpanded(mixedMesh) && mixed.skippedFaceCount == 2 &&
           mixed.positions.size() == 3 && mixed.triangles.size() == 1 &&
           mixed.normals.size() == 1 && mixed.byteCount() == 60);
    const auto noFaces = buildIndexedRenderMesh(onlyDegenerate);
    record("No upload for empty or entirely degenerate input",
           noFaces.byteCount() == 0 && noFaces.skippedFaceCount == 1 &&
           buildIndexedRenderMesh(emptyMesh).byteCount() == 0 &&
           buildIndexedRenderMesh(vertexOnly).byteCount() == 0);

    Mesh coincident = triangle;
    coincident.addVertex({1e100, 0, 0}); // Unreferenced.
    coincident.addVertex({0, 0, 0});
    coincident.addVertex({1, 0, 0});
    coincident.addVertex({0, 1, 0});
    coincident.addFace(4, 5, 6);
    const auto separate = buildIndexedRenderMesh(coincident);
    record("Distinct indices retain identity without quantizing unused vertices",
           separate.positions.size() == 6 && separate.triangles.size() == 2 &&
           separate.triangles[0] != separate.triangles[1] &&
           matchesExpanded(coincident) && coincident.vertexCount() == 7);

    const auto rejectsPrecisionLoss = [](const Mesh& mesh)
    {
        return throwsAs<std::range_error>([&]() { (void)buildIndexedRenderMesh(mesh); });
    };
    record("Indexed upload rejects collapse, reversal and underflow",
           rejectsPrecisionLoss(collapsed) && rejectsPrecisionLoss(collinear) &&
           rejectsPrecisionLoss(reversedPrecision) && rejectsPrecisionLoss(underflowTriangle));
    record("Indexed upload rejects unrepresentable positions and normals",
           throwsAs<std::overflow_error>([&]() { (void)buildIndexedRenderMesh(excessivePosition); }) &&
           throwsAs<std::overflow_error>([&]() { (void)buildIndexedRenderMesh(overflowingNormal); }));

    record("Draw batches respect texel and index limits without splitting triangles",
           drawBatchSize(12, 7, 30) == 7 && drawBatchSize(5, 7, 30) == 5 &&
           drawBatchSize(7, 7, 11) == 3 && drawBatchSize(7, 0, 30) == 0 &&
           drawBatchSize(7, 7, 2) == 0 && drawBatchSize(0, 7, 30) == 0);
    constexpr std::size_t maxDraw = 2'147'483'647;
    record("Batch sizes are independent of the old expanded byte limit",
           drawBatchSize(30'000'000, 40'000'000, maxDraw) == 30'000'000 &&
           drawBatchSize(maxDraw, maxDraw, maxDraw) == maxDraw / 3);

    // =========================================================
    // GPU MATRIX CONVERSION REGRESSION TESTS
    // =========================================================

    using slicer::math::Matrix4;
    using slicer::math::identity;
    using slicer::math::translation;
    using slicer::render::toGpuMatrix;

    const auto gpuIdentity = toGpuMatrix(identity());

    record(
        "GPU identity matrix conversion",
        gpuIdentity == std::array<float, 16>{
            1, 0, 0, 0,
            0, 1, 0, 0,
            0, 0, 1, 0,
            0, 0, 0, 1
        }
    );

    const Matrix4 translatedMatrix =
        translation({10.5, -20.25, 30.125});

    const auto gpuTranslation =
        toGpuMatrix(translatedMatrix);

    record(
        "GPU matrix preserves column-major ordering",
        gpuTranslation == std::array<float, 16>{
            1, 0, 0, 0,
            0, 1, 0, 0,
            0, 0, 1, 0,
            10.5f, -20.25f, 30.125f, 1
        }
    );

    constexpr float floatMaximum =
        std::numeric_limits<float>::max();

    constexpr double doubleFloatMaximum =
        static_cast<double>(floatMaximum);

    Matrix4 boundaryMatrix = identity();

    boundaryMatrix(0, 0) = doubleFloatMaximum;
    boundaryMatrix(1, 1) = -doubleFloatMaximum;

    const auto gpuBoundary =
        toGpuMatrix(boundaryMatrix);

    record(
        "Accept exact positive and negative GPU float limits",
        gpuBoundary[0] == floatMaximum &&
        gpuBoundary[5] == -floatMaximum &&
        boundaryMatrix(0, 0) == doubleFloatMaximum &&
        boundaryMatrix(1, 1) == -doubleFloatMaximum
    );

    record(
        "Reject matrix coefficients outside GPU float range",
        throwsAs<std::overflow_error>([&]()
        {
            Matrix4 matrix = identity();

            matrix(0, 0) = doubleFloatMaximum * 2.0;

            toGpuMatrix(matrix);
        }) &&
        throwsAs<std::overflow_error>([&]()
        {
            Matrix4 matrix = identity();

            matrix(0, 0) = -doubleFloatMaximum * 2.0;

            toGpuMatrix(matrix);
        })
    );

    record(
        "Reject non-finite GPU matrix coefficients",
        throwsAs<std::overflow_error>([]()
        {
            Matrix4 matrix = identity();

            matrix(0, 0) =
                std::numeric_limits<double>::quiet_NaN();

            toGpuMatrix(matrix);
        }) &&
        throwsAs<std::overflow_error>([]()
        {
            Matrix4 matrix = identity();

            matrix(0, 0) =
                std::numeric_limits<double>::infinity();

            toGpuMatrix(matrix);
        })
    );

    // =========================================================
    // SCENE MATRIX REGRESSION TESTS
    // =========================================================

    {
        const slicer::camera::OrbitCamera camera;

        const auto bounds =
            slicer::geometry::boundingBox(cube).value();

        const auto emptyFrame =
            slicer::render::prepareSceneMatrices(
                camera,
                1.0,
                bounds,
                nullptr
            );

        record(
            "Empty scene preserves reference projection",
            !emptyFrame.mesh &&
            emptyFrame.projection.elements() ==
                camera.projectionMatrix(1.0, bounds).elements()
        );

        slicer::scene::ObjectState object(cube, bounds);

        auto pose = object.transform().pose();

        pose.scale = {2, 3, 4};
        pose.translation = {-450, 600, -400};

        object.setPose(pose);

        const auto frame =
            slicer::render::prepareSceneMatrices(
                camera,
                1.0,
                bounds,
                &object
            );

        const auto expectedMvp = slicer::math::multiply(
            frame.projection,
            slicer::math::multiply(
                frame.view,
                object.transform().modelMatrix()
            )
        );

        record(
            "Moving the object extends clipping and updates the MVP",
            frame.mesh &&
            frame.projection(2, 2) >
                emptyFrame.projection(2, 2) &&
            frame.mesh->mvp == toGpuMatrix(expectedMvp)
        );

        // For diagonal scaling, the normal transformation
        // divides each corresponding view basis column
        // by its local scaling factor.
        bool validNormal = frame.mesh.has_value();

        for (
            std::size_t row = 0;
            row < 3 && validNormal;
            ++row
        )
        {
            for (
                std::size_t column = 0;
                column < 3;
                ++column
            )
            {
                const double expected =
                    frame.view(row, column) /
                    static_cast<double>(column + 2);

                const double actual =
                    frame.mesh->normal[3 * column + row];

                validNormal =
                    validNormal &&
                    std::abs(actual - expected) < 1e-6;
            }
        }

        record(
            "View normals use reciprocal local scales",
            validNormal
        );

        // =====================================================
        // WORLD-SPACE SUPPORT MATRICES
        // =====================================================

        record(
            "World vertices bypass the object pose",
            frame.world.mvp == toGpuMatrix(
                slicer::math::multiply(
                    frame.projection,
                    frame.view
                )
            ) &&
            frame.world.mvp != frame.mesh->mvp
        );

        const auto view = toGpuMatrix(frame.view);

        bool rigid = true;

        for (std::size_t j = 0; j < 9; ++j)
        {
            rigid = rigid &&
                frame.world.normal[j] ==
                    view[4 * (j / 3) + j % 3];
        }

        record(
            "World normals use only the camera rotation",
            rigid
        );
    }

    // =========================================================
    // SUPPORT FRAME INTEGRATION
    // =========================================================

    {
        using namespace slicer::scene;

        slicer::geometry::Mesh part;

        // Downward contact centered on the Z rotation axis.
        part.addVertex({-16, -16, 12});
        part.addVertex({16, -16, 12});
        part.addVertex({0, 16, 12});

        part.addFace(0, 2, 1);

        // A half-turn around Z moves this face into the
        // fixed support without moving either endpoint.
        part.addVertex({2, -2, 8});
        part.addVertex({5, -2, 8});
        part.addVertex({3.5, 2, 8});

        part.addFace(3, 4, 5);

        ObjectState owner(
            part,
            slicer::geometry::boundingBox(part).value()
        );

        SceneState scene;

        scene.applyPrintVolume({64, 64, 40});

        SupportCollection group;

        const auto anchor = SupportAnchor::pick(
            owner,
            {{0, 0, 0}, {0, 0, 1}, 30}
        ).value();

        const SupportProfile p{
            2, 1, 0.5,
            1, 2, 2, 1,
            8
        };

        std::optional<Support> preview{
            Support(
                anchor,
                ProjectedBase{},
                p
            )
        };

        const auto collect = [&]
        {
            return slicer::render::prepareSupportFrame(
                {},
                &owner,
                scene,
                group,
                preview
            );
        };

        const auto first = collect();

        record(
            "Preview is visible without insertion",
            first.draws.size() == 1 &&
            group.items().empty()
        );

        const auto id = group.insert(
            Support(
                anchor,
                FixedBase{-10, 0},
                p
            ),
            owner,
            scene
        ).value();

        group.select(id);

        record(
            "A colliding draft stays visible but cannot be inserted",
            collect().draws.size() == 2 &&
            !group.insert(*preview, owner, scene) &&
            group.items().size() == 1
        );

        // =====================================================
        // VISIBLE SUPPORT PICKING
        // =====================================================

        const slicer::geometry::PickRay ray{
            {-20, 0, 0.5},
            {1, 0, 0},
            40
        };

        slicer::geometry::PickHit closer{};

        closer.distance = 1;

        record(
            "Pick the visible support and respect model occlusion",
            collect().pick(ray, std::nullopt) == id &&
            !collect().pick(ray, closer) &&
            !first.pick(ray, std::nullopt)
        );

        // =====================================================
        // INVALID INTERACTIVE PREVIEW
        // =====================================================

        const auto rejected = collect();

        record(
            "A rejected draft remains red without a committed ID",
            rejected.draws.size() == 2 &&
            rejected.draws.back().invalid &&
            !rejected.draws.back().id &&
            !rejected.draws.front().invalid &&
            group.items().size() == 1
        );

        const auto originalPreview = preview;

        preview.emplace(anchor, FixedBase{31, 0}, p);
        const auto outside = slicer::render::prepareSupportFrame(
            {}, &owner, scene, group, preview, id
        );

        record(
            "An out-of-bounds foot stays editable without changing the saved mesh",
            outside.draws.size() == 1 && outside.draws.front().invalid &&
            !outside.draws.front().id && outside.bounds.maximum.x >= 33.0 &&
            !preview->evaluate(owner, scene).ready() &&
            group.items().size() == 1 && group.selected() == id
        );

        preview.emplace(anchor, FixedBase{10, 0}, p);
        const auto blockedEdit = slicer::render::prepareSupportFrame(
            {}, &owner, scene, group, preview, id
        );
        record(
            "A blocked edit replaces the old draw only while previewing",
            blockedEdit.draws.size() == 1 && blockedEdit.draws.front().invalid &&
            !blockedEdit.draws.front().id && group.items().size() == 1
        );

        preview.emplace(
            SupportAnchor::pick(
                owner,
                {{6, -4, 0}, {0, 0, 1}, 30}
            ).value(),
            ProjectedBase{},
            p
        );

        const auto both = collect();

        record(
            "Correcting the draft removes the warning without adding a support",
            both.draws.size() == 2 && !both.draws.back().invalid &&
            !both.draws.back().id && group.items().size() == 1
        );

        preview = originalPreview;

        record(
            "Bounds include the full fixed foot",
            both.draws.size() == 2 &&
            both.draws.front().selected &&
            both.bounds.minimum.x <= -12.0
        );

        const auto editing =
            slicer::render::prepareSupportFrame(
                {},
                &owner,
                scene,
                group,
                preview,
                id
            );

        record(
            "Edit preview replaces only the selected draw",
            editing.draws.size() == 1 && !editing.draws.front().invalid &&
            first.draws.size() == 1 &&
            editing.draws.front().mesh ==
                first.draws.front().mesh &&
            group.items().size() == 1
        );

        preview.reset();

        const auto last = collect();

        record(
            "Cancel keeps the committed mesh",
            last.draws.size() == 1 &&
            both.draws.size() == 2 &&
            last.draws.front().mesh ==
                both.draws.front().mesh
        );

        using Approach = Support::Approach;

        const auto& saved = group.items().at(id);

        const auto original = owner.transform().pose();

        const auto showsConflict = [&]
        {
            const auto frame = collect();
            return frame.draws.size() == 1 &&
                   frame.draws.front().invalid &&
                   frame.draws.front().id == id &&
                   frame.draws.front().selected &&
                   frame.pick(ray, std::nullopt) == id;
        };

        auto pose = original;

        // Rotate an obstacle into the support while
        // preserving the support endpoints.
        pose.rotation = slicer::math::Quaternion(
            0, 0, 0, 1
        );

        owner.setPose(pose);

        record(
            "A rotated obstacle blocks an unchanged support axis",
            showsConflict() &&
            saved.approach(owner, scene) == Approach::Blocked &&
            group.selected() == id
        );

        // Invert the contact normal with a half-turn
        // around the X axis.
        pose.rotation = slicer::math::Quaternion(
            0, 1, 0, 0
        );

        owner.setPose(pose);

        record(
            "An inverted contact leaves the support visible and selectable",
            showsConflict() &&
            saved.approach(owner, scene) == Approach::WrongSide &&
            group.items().size() == 1
        );

        // A fixed foot remains stationary while
        // the object moves horizontally.
        pose = original;

        pose.translation.x = -20;

        owner.setPose(pose);

        record(
            "Translation can obstruct a support with a fixed base",
            showsConflict() &&
            saved.approach(owner, scene) == Approach::Blocked
        );

        // Restore the initial pose and verify that
        // the original support becomes valid again.
        owner.setPose(original);

        record(
            "Restoring the pose clears the conflict",
            collect().draws.size() == 1 && !collect().draws.front().invalid &&
            saved.approach(owner, scene) == Approach::Clear &&
            group.selected() == id
        );

        scene.applyPrintVolume({64, 64, 10});
        record(
            "Reduced height preserves the red support without validating it",
            showsConflict() && !saved.evaluate(owner, scene).ready()
        );

        scene.clearPrintVolume();

        record(
            "Missing print limits do not submit stale geometry",
            collect().draws.empty() &&
            group.items().size() == 1
        );
    }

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