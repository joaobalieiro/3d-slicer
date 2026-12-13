#include <cmath>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <stdexcept>
#include <string>
#include <string_view>

#include "ImportTestSupport.hpp"

#include "io/ImportedModel.hpp"
#include "camera/OrbitCamera.hpp"
#include "math/Matrix.hpp"
#include "render/RenderMesh.hpp"
#include "render/ReferenceGrid.hpp"

using namespace slicer::tests;

using slicer::io::ImportedModel;
using slicer::io::MeshFormat;
using slicer::io::MeshLoadResult;
using slicer::io::loadImportedModel;
using slicer::io::loadMesh;

using slicer::geometry::Mesh;
using slicer::geometry::AABB;

using slicer::math::Vector3;

using slicer::camera::OrbitCamera;

using slicer::render::buildRenderMesh;
using slicer::render::buildReferenceGrid;

namespace
{
    // =========================================================
    // CONTROLLED MODEL FIXTURES
    // =========================================================

    constexpr std::string_view ASCII_STL =
        "solid reference\n"
        "facet normal 0 0 1\n"
        "outer loop\n"
        "vertex 0 0 0\n"
        "vertex 20 0 0\n"
        "vertex 0 10 0\n"
        "endloop\n"
        "endfacet\n"
        "endsolid reference\n";

    constexpr std::string_view TRIANGLE_OBJ =
        "v 0 0 0\n"
        "v 20 0 0\n"
        "v 0 10 0\n"
        "f 1 2 3\n";

    constexpr std::string_view QUAD_OBJ =
        "v 0 0 0\n"
        "v 20 0 0\n"
        "v 20 10 0\n"
        "v 0 10 0\n"
        "f 1 2 3 4\n";

    constexpr std::string_view PYRAMID_OBJ =
        "v -10 -10 0\n"
        "v 10 -10 0\n"
        "v 10 10 0\n"
        "v -10 10 0\n"
        "v 0 0 25\n"
        "f 1 3 2\n"
        "f 1 4 3\n"
        "f 1 2 5\n"
        "f 2 3 5\n"
        "f 3 4 5\n"
        "f 4 1 5\n";

    constexpr std::string_view DEGENERATE_OBJ =
        "v 0 0 0\n"
        "v 10 0 0\n"
        "v 20 0 0\n"
        "f 1 2 3\n";

    // =========================================================
    // INDEPENDENT BINARY STL FIXTURE
    // =========================================================

    Bytes makeBinaryTriangle(
        bool nonzeroAttribute = true
    )
    {
        constexpr std::size_t HEADER_SIZE = 84;
        constexpr std::size_t RECORD_SIZE = 50;

        Bytes bytes(
            HEADER_SIZE + RECORD_SIZE,
            0
        );

        // Encode a single triangle independently of
        // the STL reader and host byte order.
        bytes[80] = 0x01;

        // IEEE 754 single-precision values:
        //
        // 1.0f  = 0x3F800000
        // 20.0f = 0x41A00000
        // 10.0f = 0x41200000
        //
        // All records use little-endian byte order.

        // Normal Z = 1.
        bytes[HEADER_SIZE + 10] = 0x80;
        bytes[HEADER_SIZE + 11] = 0x3f;

        // Second vertex X = 20.
        bytes[HEADER_SIZE + 26] = 0xa0;
        bytes[HEADER_SIZE + 27] = 0x41;

        // Third vertex Y = 10.
        bytes[HEADER_SIZE + 42] = 0x20;
        bytes[HEADER_SIZE + 43] = 0x41;

        if (nonzeroAttribute)
        {
            // Preserve a nonzero binary STL attribute
            // field for metadata propagation testing.
            bytes[HEADER_SIZE + 48] = 0x01;
        }

        return bytes;
    }

    // =========================================================
    // MODEL FIXTURE LOADING
    // =========================================================

    ImportedModel loadTextFixture(
        const fs::path& path,
        std::string_view content
    )
    {
        writeText(path, content);

        return loadImportedModel(path);
    }

    ImportedModel loadBinaryFixture(
        const fs::path& path,
        bool nonzeroAttribute = true
    )
    {
        writeBinary(
            path,
            makeBinaryTriangle(nonzeroAttribute)
        );

        return loadImportedModel(path);
    }

    // =========================================================
    // MODEL METADATA VALIDATION
    // =========================================================

    bool matchesBounds(
        const ImportedModel& model,
        const Vector3& minimum,
        const Vector3& maximum,
        const Vector3& dimensions
    )
    {
        return
            matchesVector(
                model.bounds.minimum,
                minimum
            ) &&
            matchesVector(
                model.bounds.maximum,
                maximum
            ) &&
            matchesVector(
                model.dimensions,
                dimensions
            );
    }

    bool matchesTriangle(
        const ImportedModel& model,
        MeshFormat expectedFormat,
        std::size_t expectedAttributeCount = 0
    )
    {
        const auto& imported = model.imported;
        const auto& mesh = imported.mesh;

        if (
            imported.format != expectedFormat ||
            imported.sourceFaceCount != 1 ||
            imported.triangulatedPolygonCount != 0 ||
            imported.nonZeroAttributeCount !=
                expectedAttributeCount ||
            mesh.vertexCount() != 3 ||
            mesh.faceCount() != 1
        )
        {
            return false;
        }

        return
            matchesVector(
                mesh.vertices()[0],
                {0.0, 0.0, 0.0}
            ) &&
            matchesVector(
                mesh.vertices()[1],
                {20.0, 0.0, 0.0}
            ) &&
            matchesVector(
                mesh.vertices()[2],
                {0.0, 10.0, 0.0}
            ) &&
            matchesFace(
                mesh, 0, {0, 1, 2}
            ) &&
            matchesBounds(
                model,
                {0.0, 0.0, 0.0},
                {20.0, 10.0, 0.0},
                {20.0, 10.0, 0.0}
            );
    }

    // =========================================================
    // EXACT SOURCE MESH COMPARISON
    // =========================================================

    bool sameMesh(
        const Mesh& first,
        const Mesh& second
    )
    {
        if (
            first.vertexCount() !=
                second.vertexCount() ||
            first.faceCount() !=
                second.faceCount()
        )
        {
            return false;
        }

        // The model wrapper must not introduce
        // coordinate conversion or geometric changes.
        for (
            std::size_t i = 0;
            i < first.vertexCount();
            ++i
        )
        {
            const auto& a = first.vertices()[i];
            const auto& b = second.vertices()[i];

            if (
                a.x != b.x ||
                a.y != b.y ||
                a.z != b.z
            )
            {
                return false;
            }
        }

        for (
            std::size_t i = 0;
            i < first.faceCount();
            ++i
        )
        {
            if (
                first.faces()[i].indices !=
                second.faces()[i].indices
            )
            {
                return false;
            }
        }

        return true;
    }

    bool sameImportResult(
        const MeshLoadResult& first,
        const MeshLoadResult& second
    )
    {
        return
            first.format == second.format &&
            first.sourceFaceCount ==
                second.sourceFaceCount &&
            first.triangulatedPolygonCount ==
                second.triangulatedPolygonCount &&
            first.nonZeroAttributeCount ==
                second.nonZeroAttributeCount &&
            sameMesh(first.mesh, second.mesh);
    }

    // =========================================================
    // CAMERA INTEGRATION VALIDATION
    // =========================================================

    bool fitsBounds(
        const ImportedModel& model,
        double aspectRatio
    )
    {
        OrbitCamera camera;

        const auto references =
            buildReferenceGrid();

        camera.fitToBounds(
            model.bounds,
            aspectRatio
        );

        // Match the application's shared projection
        // while framing only the imported model.
        const auto vp = slicer::math::multiply(
            camera.projectionMatrix(
                aspectRatio,
                references.bounds
            ),
            camera.viewMatrix()
        );

        const auto& a = model.bounds.minimum;
        const auto& b = model.bounds.maximum;

        // Every corner of the imported model's AABB
        // must belong to the perspective frustum.
        for (const double x : {a.x, b.x})
        {
            for (const double y : {a.y, b.y})
            {
                for (const double z : {a.z, b.z})
                {
                    const auto clip =
                        slicer::math::transform(
                            vp,
                            {x, y, z, 1.0}
                        );

                    if (
                        !std::isfinite(clip.w) ||
                        clip.w <= 0.0
                    )
                    {
                        return false;
                    }

                    const double ndcX =
                        clip.x / clip.w;

                    const double ndcY =
                        clip.y / clip.w;

                    const double ndcZ =
                        clip.z / clip.w;

                    if (
                        !std::isfinite(ndcX) ||
                        !std::isfinite(ndcY) ||
                        !std::isfinite(ndcZ) ||
                        std::abs(ndcX) >
                            1.0 + TEST_EPSILON ||
                        std::abs(ndcY) >
                            1.0 + TEST_EPSILON ||
                        std::abs(ndcZ) >
                            1.0 + TEST_EPSILON
                    )
                    {
                        return false;
                    }
                }
            }
        }

        return true;
    }

    // =========================================================
    // EXCEPTION PROPAGATION
    // =========================================================

    template<typename Operation>
    std::string errorMessage(
        Operation&& operation
    )
    {
        try
        {
            (void)operation();
        }
        catch (const std::runtime_error& error)
        {
            return error.what();
        }

        return {};
    }

    bool preservesReaderError(
        const fs::path& path
    )
    {
        // A model wrapper must propagate the original
        // reader error rather than hide its diagnostics.
        const auto readerError = errorMessage(
            [&]()
            {
                return loadMesh(path);
            }
        );

        const auto modelError = errorMessage(
            [&]()
            {
                return loadImportedModel(path);
            }
        );

        return
            !readerError.empty() &&
            readerError == modelError;
    }
}

/**
 * @brief Validates imported model storage and integration.
 *
 * Checks standardized import metadata, original mesh
 * preservation, cached geometric properties, filesystem
 * paths, render attribute preparation, camera framing
 * and exception propagation.
 *
 * All fixtures are generated in an exclusive temporary
 * directory and removed through RAII.
 *
 * Independent of Qt, OpenGL and external model files.
 */
int main()
{
    try
    {
        const TemporaryDirectory temporary(
            "slicer-imported-model-tests"
        );

        TestRunner tests;

        // =====================================================
        // FILE FORMATS AND SOURCE PATHS - 7 TESTS
        // =====================================================

        tests.run("Imported model from ASCII STL", [&]()
        {
            const auto path =
                temporary.path() / "ascii.stl";

            const auto model =
                loadTextFixture(path, ASCII_STL);

            return
                model.sourcePath == path &&
                matchesTriangle(
                    model,
                    MeshFormat::StlAscii
                );
        });

        tests.run("Imported model from binary STL", [&]()
        {
            const auto path =
                temporary.path() / "binary.stl";

            const auto model =
                loadBinaryFixture(path);

            return
                model.sourcePath == path &&
                matchesTriangle(
                    model,
                    MeshFormat::StlBinary,
                    1
                );
        });

        tests.run("Imported model from OBJ", [&]()
        {
            const auto path =
                temporary.path() / "triangle.obj";

            const auto model =
                loadTextFixture(
                    path,
                    TRIANGLE_OBJ
                );

            return
                model.sourcePath == path &&
                matchesTriangle(
                    model,
                    MeshFormat::Obj
                );
        });

        tests.run("OBJ polygon triangulation metadata", [&]()
        {
            const auto model = loadTextFixture(
                temporary.path() / "quad.obj",
                QUAD_OBJ
            );

            const auto& imported =
                model.imported;

            return
                imported.format == MeshFormat::Obj &&
                imported.sourceFaceCount == 1 &&
                imported.triangulatedPolygonCount == 1 &&
                imported.nonZeroAttributeCount == 0 &&
                imported.mesh.vertexCount() == 4 &&
                imported.mesh.faceCount() == 2 &&
                matchesFace(
                    imported.mesh, 0, {0, 1, 2}
                ) &&
                matchesFace(
                    imported.mesh, 1, {0, 2, 3}
                );
        });

        tests.run("Binary STL zero attribute metadata", [&]()
        {
            const auto model = loadBinaryFixture(
                temporary.path() / "zero-attribute.stl",
                false
            );

            return matchesTriangle(
                model,
                MeshFormat::StlBinary,
                0
            );
        });

        tests.run("Case-insensitive model extension", [&]()
        {
            const auto path =
                temporary.path() / "triangle.StL";

            const auto model =
                loadTextFixture(path, ASCII_STL);

            return
                model.sourcePath == path &&
                matchesTriangle(
                    model,
                    MeshFormat::StlAscii
                );
        });

        tests.run("Model path preserves spaces and Unicode", [&]()
        {
            // Use a UTF-16 literal independently of
            // the compiler's source character encoding.
            const fs::path filename{
                u"model \u00E7\u00E3\u00DF.OBJ"
            };

            const auto path =
                temporary.path() / filename;

            const auto model =
                loadTextFixture(
                    path,
                    TRIANGLE_OBJ
                );

            return
                model.sourcePath == path &&
                model.sourcePath.filename() ==
                    filename &&
                matchesTriangle(
                    model,
                    MeshFormat::Obj
                );
        });

        // =====================================================
        // GEOMETRIC METADATA - 12 TESTS
        // =====================================================

        tests.run("Translated negative model bounds", [&]()
        {
            const auto model = loadTextFixture(
                temporary.path() / "negative.obj",
                "v -30 -20 -10\n"
                "v -10 -20 -10\n"
                "v -30 -5 -5\n"
                "f 1 2 3\n"
            );

            // The origin is outside the model.
            // Bounds must start from actual vertices.
            return matchesBounds(
                model,
                {-30.0, -20.0, -10.0},
                {-10.0, -5.0, -5.0},
                {20.0, 15.0, 5.0}
            );
        });

        tests.run("Planar XY model has zero height", [&]()
        {
            const auto model = loadTextFixture(
                temporary.path() / "planar-xy.obj",
                TRIANGLE_OBJ
            );

            return
                model.dimensions.z == 0.0 &&
                matchesBounds(
                    model,
                    {0.0, 0.0, 0.0},
                    {20.0, 10.0, 0.0},
                    {20.0, 10.0, 0.0}
                );
        });

        tests.run("Planar YZ model has zero width", [&]()
        {
            const auto model = loadTextFixture(
                temporary.path() / "planar-yz.obj",
                "v 5 -10 -15\n"
                "v 5 10 -15\n"
                "v 5 -10 15\n"
                "f 1 2 3\n"
            );

            return
                model.dimensions.x == 0.0 &&
                matchesBounds(
                    model,
                    {5.0, -10.0, -15.0},
                    {5.0, 10.0, 15.0},
                    {0.0, 20.0, 30.0}
                );
        });

        tests.run("Bounds include unreferenced vertices", [&]()
        {
            const auto model = loadTextFixture(
                temporary.path() / "unreferenced.obj",
                "v 0 0 0\n"
                "v 20 0 0\n"
                "v 0 10 0\n"
                "v -100 200 50\n"
                "f 1 2 3\n"
            );

            return
                model.imported.mesh.vertexCount() == 4 &&
                model.imported.mesh.faceCount() == 1 &&
                matchesBounds(
                    model,
                    {-100.0, 0.0, 0.0},
                    {20.0, 200.0, 50.0},
                    {120.0, 200.0, 50.0}
                );
        });

        tests.run("Original coordinates and winding preserved", [&]()
        {
            const auto model = loadTextFixture(
                temporary.path() / "original.obj",
                "v 12.125 25.5 -7.25\n"
                "v 32.125 25.5 -7.25\n"
                "v 12.125 35.5 -7.25\n"
                "f 3 2 1\n"
            );

            const auto& mesh =
                model.imported.mesh;

            return
                mesh.vertexCount() == 3 &&
                matchesVector(
                    mesh.vertices()[0],
                    {12.125, 25.5, -7.25}
                ) &&
                matchesVector(
                    mesh.vertices()[1],
                    {32.125, 25.5, -7.25}
                ) &&
                matchesVector(
                    mesh.vertices()[2],
                    {12.125, 35.5, -7.25}
                ) &&
                matchesFace(
                    mesh, 0, {2, 1, 0}
                );
        });

        tests.run("Original duplicate OBJ vertices preserved", [&]()
        {
            const auto model = loadTextFixture(
                temporary.path() / "duplicate-vertices.obj",
                "v 0 0 0\n"
                "v 20 0 0\n"
                "v 0 10 0\n"
                "v 0 0 0\n"
                "f 4 2 3\n"
            );

            const auto& mesh =
                model.imported.mesh;

            return
                mesh.vertexCount() == 4 &&
                matchesVector(
                    mesh.vertices()[0],
                    mesh.vertices()[3]
                ) &&
                matchesFace(
                    mesh, 0, {3, 1, 2}
                );
        });

        tests.run("Original duplicate faces preserved", [&]()
        {
            const auto model = loadTextFixture(
                temporary.path() / "duplicate-faces.obj",
                "v 0 0 0\n"
                "v 20 0 0\n"
                "v 0 10 0\n"
                "f 1 2 3\n"
                "f 1 2 3\n"
            );

            const auto& imported =
                model.imported;

            return
                imported.sourceFaceCount == 2 &&
                imported.mesh.faceCount() == 2 &&
                matchesFace(
                    imported.mesh, 0, {0, 1, 2}
                ) &&
                matchesFace(
                    imported.mesh, 1, {0, 1, 2}
                );
        });

        tests.run("Collinear triangle remains importable", [&]()
        {
            const auto model = loadTextFixture(
                temporary.path() / "collinear.obj",
                DEGENERATE_OBJ
            );

            // Structural import and graphical
            // renderability are separate concerns.
            return
                model.imported.mesh.faceCount() == 1 &&
                matchesBounds(
                    model,
                    {0.0, 0.0, 0.0},
                    {20.0, 0.0, 0.0},
                    {20.0, 0.0, 0.0}
                );
        });

        tests.run("Small nonzero model dimensions preserved", [&]()
        {
            const auto model = loadTextFixture(
                temporary.path() / "small.obj",
                "v 0 0 0\n"
                "v 1e-12 0 0\n"
                "v 0 2e-12 0\n"
                "f 1 2 3\n"
            );

            // Use a scale-appropriate tolerance.
            // The ordinary absolute test tolerance
            // would incorrectly accept zero dimensions.
            return
                model.dimensions.x > 0.0 &&
                model.dimensions.y > 0.0 &&
                matchesScalar(
                    model.dimensions.x,
                    1e-12,
                    1e-24
                ) &&
                matchesScalar(
                    model.dimensions.y,
                    2e-12,
                    1e-24
                ) &&
                model.dimensions.z == 0.0;
        });

        tests.run("Large finite CPU-side dimensions", [&]()
        {
            const auto model = loadTextFixture(
                temporary.path() / "large.obj",
                "v 0 0 0\n"
                "v 1e100 0 0\n"
                "v 0 2e100 0\n"
                "f 1 2 3\n"
            );

            // CPU geometry may be representable even
            // when conversion to GPU float is impossible.
            return
                std::isfinite(model.dimensions.x) &&
                std::isfinite(model.dimensions.y) &&
                matchesScalar(
                    model.dimensions.x / 1e100,
                    1.0
                ) &&
                matchesScalar(
                    model.dimensions.y / 1e100,
                    2.0
                ) &&
                model.dimensions.z == 0.0;
        });

        tests.run("Three-dimensional pyramid metadata", [&]()
        {
            const auto model = loadTextFixture(
                temporary.path() / "pyramid.obj",
                PYRAMID_OBJ
            );

            return
                model.imported.mesh.vertexCount() == 5 &&
                model.imported.mesh.faceCount() == 6 &&
                matchesBounds(
                    model,
                    {-10.0, -10.0, 0.0},
                    {10.0, 10.0, 25.0},
                    {20.0, 20.0, 25.0}
                ) &&
                matchesVector(
                    model.bounds.center(),
                    {0.0, 0.0, 12.5}
                );
        });

        tests.run("Coincident vertices produce zero dimensions", [&]()
        {
            const auto model = loadTextFixture(
                temporary.path() / "coincident.obj",
                "v 4 5 6\n"
                "v 4 5 6\n"
                "v 4 5 6\n"
                "f 1 2 3\n"
            );

            return
                model.imported.mesh.vertexCount() == 3 &&
                model.imported.mesh.faceCount() == 1 &&
                matchesBounds(
                    model,
                    {4.0, 5.0, 6.0},
                    {4.0, 5.0, 6.0},
                    {0.0, 0.0, 0.0}
                );
        });

        // =====================================================
        // MODULE INTEGRATION - 4 TESTS
        // =====================================================

        tests.run("Model preserves common loader result", [&]()
        {
            const auto path =
                temporary.path() / "equivalence.obj";

            const auto model =
                loadTextFixture(path, QUAD_OBJ);

            const auto direct =
                loadMesh(path);

            // Compare the complete indexed geometry
            // and all standardized import metadata.
            return
                model.sourcePath == path &&
                sameImportResult(
                    model.imported,
                    direct
                );
        });

        tests.run("Render preparation preserves original model", [&]()
        {
            const auto path =
                temporary.path() / "mixed-geometry.obj";

            const auto model = loadTextFixture(
                path,
                "v 0 0 0\n"
                "v 20 0 0\n"
                "v 0 10 0\n"
                "v 40 0 0\n"
                "f 1 2 3\n"
                "f 1 2 4\n"
            );

            const auto original =
                loadMesh(path);

            const auto renderData =
                buildRenderMesh(
                    model.imported.mesh
                );

            // The degenerate face is skipped only
            // in the graphical representation.
            return
                renderData.skippedFaceCount == 1 &&
                renderData.vertexCount() == 3 &&
                renderData.attributes.size() == 18 &&
                model.imported.mesh.faceCount() == 2 &&
                sameImportResult(
                    model.imported,
                    original
                ) &&
                matchesBounds(
                    model,
                    {0.0, 0.0, 0.0},
                    {40.0, 10.0, 0.0},
                    {40.0, 10.0, 0.0}
                );
        });

        tests.run("Imported model framing with spatial references", [&]()
        {
            const auto model = loadTextFixture(
                temporary.path() / "framing.obj",
                PYRAMID_OBJ
            );

            // Validate the imported model in both
            // wide and narrow graphical viewports.
            return
                fitsBounds(model, 16.0 / 9.0) &&
                fitsBounds(model, 1.0) &&
                fitsBounds(model, 0.5);
        });

        tests.run("Independent models preserve their own geometry", [&]()
        {
            const auto firstPath =
                temporary.path() / "first.obj";

            const auto secondPath =
                temporary.path() / "second.obj";

            const auto first =
                loadTextFixture(
                    firstPath,
                    TRIANGLE_OBJ
                );

            const auto second =
                loadTextFixture(
                    secondPath,
                    PYRAMID_OBJ
                );

            // Loading another file must not overwrite
            // existing model geometry or metadata.
            return
                first.sourcePath == firstPath &&
                second.sourcePath == secondPath &&
                matchesTriangle(
                    first,
                    MeshFormat::Obj
                ) &&
                second.imported.mesh.vertexCount() == 5 &&
                second.imported.mesh.faceCount() == 6 &&
                matchesBounds(
                    second,
                    {-10.0, -10.0, 0.0},
                    {10.0, 10.0, 25.0},
                    {20.0, 20.0, 25.0}
                );
        });

        // =====================================================
        // ERROR PROPAGATION - 5 TESTS
        // =====================================================

        tests.run("Reject unsupported model extension", [&]()
        {
            const auto path =
                temporary.path() / "unsupported.txt";

            writeText(path, TRIANGLE_OBJ);

            return rejects(
                [&]()
                {
                    return loadImportedModel(path);
                },
                "Unsupported mesh file extension."
            );
        });

        tests.run("Reject missing model file", [&]()
        {
            const auto path =
                temporary.path() / "missing.obj";

            return rejects(
                [&]()
                {
                    return loadImportedModel(path);
                },
                "Unable to open OBJ file."
            );
        });

        tests.run("Preserve malformed OBJ reader error", [&]()
        {
            const auto path =
                temporary.path() / "invalid.obj";

            writeText(
                path,
                "v 0 0 0\n"
                "v 1 0 0\n"
                "v 0 1 0\n"
                "f 1 2 100\n"
            );

            return preservesReaderError(path);
        });

        tests.run("Preserve incomplete STL reader error", [&]()
        {
            const auto path =
                temporary.path() / "incomplete.stl";

            writeText(
                path,
                "solid incomplete\n"
                "facet normal 0 0 1\n"
                "outer loop\n"
                "vertex 0 0 0\n"
            );

            return preservesReaderError(path);
        });

        tests.run("Reject unrepresentable model dimensions", [&]()
        {
            const auto path =
                temporary.path() / "overflow.obj";

            writeText(
                path,
                "v -1e308 0 0\n"
                "v 1e308 0 0\n"
                "v 0 1 0\n"
                "f 1 2 3\n"
            );

            // The original reader accepts finite
            // coordinates and valid triangle indices.
            // The dimension calculation must reject
            // the unrepresentable bounding box extent.
            const auto imported = loadMesh(path);

            if (
                imported.mesh.vertexCount() != 3 ||
                imported.mesh.faceCount() != 1
            )
            {
                return false;
            }

            try
            {
                (void)loadImportedModel(path);
            }
            catch (const std::overflow_error& error)
            {
                return
                    std::string_view(error.what())
                        .find(
                            "Bounding box dimensions"
                        ) != std::string_view::npos;
            }

            return false;
        });

        return tests.finish();
    }
    catch (const std::exception& error)
    {
        std::cerr
            << "Test environment failure: "
            << error.what() << '\n';

        return EXIT_FAILURE;
    }
}