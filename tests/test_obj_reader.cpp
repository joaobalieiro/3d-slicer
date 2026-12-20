#include <array>
#include <cmath>
#include <string>
#include <string_view>
#include <vector>

#include "ImportTestSupport.hpp"

#include "io/ObjReader.hpp"
#include "geometry/MeshGeometry.hpp"
#include "geometry/MeshTopology.hpp"
#include "render/RenderMesh.hpp"

using namespace slicer::tests;

using slicer::io::readObj;
using slicer::io::ObjImportResult;

using slicer::geometry::Mesh;
using slicer::geometry::faceArea;
using slicer::geometry::surfaceArea;
using slicer::geometry::faceUnitNormal;
using slicer::geometry::boundingBox;
using slicer::geometry::countDegenerateFaces;
using slicer::geometry::analyzeTopology;
using slicer::geometry::adjacentFaces;

using slicer::math::Vector3;
using slicer::math::dot;

using slicer::render::buildRenderMesh;

namespace
{
    // =========================================================
    // REFERENCE OBJ FIXTURES
    // =========================================================

    const std::string TRIANGLE_VERTICES =
        "v 0 0 0\n"
        "v 1 0 0\n"
        "v 0 1 0\n";

    const std::string TRIANGLE_OBJ =
        TRIANGLE_VERTICES +
        "f 1 2 3\n";

    const std::string SQUARE_VERTICES =
        "v 0 0 0\n"
        "v 10 0 0\n"
        "v 10 10 0\n"
        "v 0 10 0\n";

    const std::string SQUARE_OBJ =
        SQUARE_VERTICES +
        "f 1 2 3 4\n";

    const std::string ATTRIBUTE_DECLARATIONS =
        "vt 0 0\n"
        "vt 1 1\n"
        "vn 0 0 1\n";

    const std::string CUBE_OBJ =
        "o Cube\n"
        "v -10 -10 -10\n"
        "v 10 -10 -10\n"
        "v 10 10 -10\n"
        "v -10 10 -10\n"
        "v -10 -10 10\n"
        "v 10 -10 10\n"
        "v 10 10 10\n"
        "v -10 10 10\n"

        // Six outward-oriented quadrilateral faces.
        "f 1 4 3 2\n"
        "f 5 6 7 8\n"
        "f 1 2 6 5\n"
        "f 2 3 7 6\n"
        "f 3 4 8 7\n"
        "f 4 1 5 8\n";

    // =========================================================
    // REFERENCE TRIANGLE VALIDATION
    // =========================================================

    bool validateTriangle(
        const ObjImportResult& result
    )
    {
        const auto& mesh = result.mesh;

        if (
            result.sourceFaceCount != 1 ||
            result.triangulatedPolygonCount != 0 ||
            mesh.vertexCount() != 3 ||
            mesh.faceCount() != 1
        )
        {
            return false;
        }

        const auto normal =
            faceUnitNormal(mesh, 0);

        return
            matchesVector(
                mesh.vertices()[0],
                {0, 0, 0}
            ) &&
            matchesVector(
                mesh.vertices()[1],
                {1, 0, 0}
            ) &&
            matchesVector(
                mesh.vertices()[2],
                {0, 1, 0}
            ) &&
            matchesFace(mesh, 0, {0, 1, 2}) &&
            matchesScalar(faceArea(mesh, 0), 0.5) &&
            normal.has_value() &&
            matchesVector(*normal, {0, 0, 1});
    }

    // =========================================================
    // REFERENCE SQUARE VALIDATION
    // =========================================================

    bool validateSquare(
        const ObjImportResult& result
    )
    {
        const auto& mesh = result.mesh;

        if (
            result.sourceFaceCount != 1 ||
            result.triangulatedPolygonCount != 1 ||
            mesh.vertexCount() != 4 ||
            mesh.faceCount() != 2
        )
        {
            return false;
        }

        const auto box =
            boundingBox(mesh);

        const auto topology =
            analyzeTopology(mesh);

        const auto graphics =
            buildRenderMesh(mesh);

        // Independent reference: positions followed
        // by unit normals for six graphical vertices.
        const std::vector<float> expectedAttributes{
            0,  0,  0,  0, 0, 1,
            10, 0,  0,  0, 0, 1,
            10, 10, 0,  0, 0, 1,

            0,  0,  0,  0, 0, 1,
            10, 10, 0,  0, 0, 1,
            0,  10, 0,  0, 0, 1
        };

        return
            matchesFace(mesh, 0, {0, 1, 2}) &&
            matchesFace(mesh, 1, {0, 2, 3}) &&
            matchesScalar(faceArea(mesh, 0), 50.0) &&
            matchesScalar(faceArea(mesh, 1), 50.0) &&
            matchesScalar(surfaceArea(mesh), 100.0) &&
            box.has_value() &&
            matchesVector(
                box->dimensions(),
                {10, 10, 0}
            ) &&
            topology.edges.size() == 5 &&
            topology.boundaryEdgeCount == 4 &&
            topology.twoFaceEdgeCount == 1 &&
            topology.nonManifoldEdgeCount == 0 &&
            topology.inconsistentWindingEdgeCount == 0 &&
            topology.componentCount == 1 &&
            adjacentFaces(topology, 0) ==
                std::vector<std::size_t>{1} &&
            adjacentFaces(topology, 1) ==
                std::vector<std::size_t>{0} &&
            graphics.vertexCount() == 6 &&
            graphics.skippedFaceCount == 0 &&
            graphics.attributes == expectedAttributes;
    }

    // =========================================================
    // REFERENCE CUBE VALIDATION
    // =========================================================

    bool validateCube(
        const ObjImportResult& result
    )
    {
        const auto& mesh = result.mesh;

        if (
            result.sourceFaceCount != 6 ||
            result.triangulatedPolygonCount != 6 ||
            mesh.vertexCount() != 8 ||
            mesh.faceCount() != 12
        )
        {
            return false;
        }

        const auto box =
            boundingBox(mesh);

        const auto topology =
            analyzeTopology(mesh);

        const auto graphics =
            buildRenderMesh(mesh);

        if (
            !box ||
            !matchesVector(
                box->minimum,
                {-10, -10, -10}
            ) ||
            !matchesVector(
                box->maximum,
                {10, 10, 10}
            ) ||
            !matchesVector(
                box->dimensions(),
                {20, 20, 20}
            ) ||
            !matchesVector(
                box->center(),
                {0, 0, 0}
            ) ||
            !matchesScalar(surfaceArea(mesh), 2400.0) ||
            countDegenerateFaces(mesh, 0.0) != 0 ||
            topology.edges.size() != 18 ||
            topology.boundaryEdgeCount != 0 ||
            topology.twoFaceEdgeCount != 18 ||
            topology.nonManifoldEdgeCount != 0 ||
            topology.inconsistentWindingEdgeCount != 0 ||
            topology.componentCount != 1 ||
            topology.analyzedFaceCount != 12 ||
            topology.skippedRepeatedIndexFaceCount != 0 ||
            graphics.vertexCount() != 36 ||
            graphics.attributes.size() != 216 ||
            graphics.skippedFaceCount != 0
        )
        {
            return false;
        }

        // Expected normals for the six original
        // quadrilateral faces, in source order.
        const std::array<Vector3, 6> expectedNormals{
            Vector3{0, 0, -1},
            Vector3{0, 0, 1},
            Vector3{0, -1, 0},
            Vector3{1, 0, 0},
            Vector3{0, 1, 0},
            Vector3{-1, 0, 0}
        };

        for (
            std::size_t i = 0;
            i < mesh.faceCount();
            ++i
        )
        {
            const auto normal =
                faceUnitNormal(mesh, i);

            const auto expected =
                expectedNormals[i / 2];

            const auto& face =
                mesh.faces()[i];

            if (
                !normal ||
                !matchesVector(*normal, expected) ||
                !matchesScalar(
                    faceArea(mesh, i),
                    200.0
                )
            )
            {
                return false;
            }

            // Validate actual graphical positions
            // and normals, not only buffer size.
            for (std::size_t j = 0; j < 3; ++j)
            {
                const auto& position =
                    mesh.vertices()[face.indices[j]];

                const std::size_t offset =
                    (i * 3 + j) * 6;

                const Vector3 gpuPosition{
                    graphics.attributes[offset],
                    graphics.attributes[offset + 1],
                    graphics.attributes[offset + 2]
                };

                const Vector3 gpuNormal{
                    graphics.attributes[offset + 3],
                    graphics.attributes[offset + 4],
                    graphics.attributes[offset + 5]
                };

                if (
                    !matchesVector(
                        gpuPosition,
                        position
                    ) ||
                    !matchesVector(
                        gpuNormal,
                        expected
                    ) ||
                    !matchesScalar(
                        dot(expected, position),
                        10.0
                    )
                )
                {
                    return false;
                }
            }
        }

        return true;
    }

    struct InvalidObjCase
    {
        const char* name;

        std::string content;

        const char* expectedMessage;
    };
}

/**
 * @brief Validates polygonal OBJ import and triangulation.
 *
 * Includes parsing, index resolution, geometry,
 * topology, rendering attributes and invalid input.
 */
int main()
{
    try
    {
        const TemporaryDirectory temporary(
            "slicer-obj-tests"
        );

        TestRunner tests;

        const auto fixturePath =
            temporary.path() / "fixture.obj";

        const auto import = [&](
            std::string_view content
        )
        {
            writeText(fixturePath, content);

            return readObj(fixturePath);
        };

        // =====================================================
        // VALID INPUT AND NUMERIC PARSING
        // =====================================================

        tests.run("OBJ triangle structure and geometry", [&]()
        {
            return validateTriangle(
                import(TRIANGLE_OBJ)
            );
        });

        tests.run("OBJ CRLF, comments and whitespace", [&]()
        {
            return validateTriangle(
                import(
                    "# Reference triangle\r\n"
                    "\r\n"
                    "\tv 0 0 0 # Origin\r\n"
                    " v\t1\t0\t0\r\n"
                    "v 0 1 0\r\n"
                    "  f 1 2 3 # Face"
                )
            );
        });

        tests.run("OBJ signed and scientific coordinates", [&]()
        {
            const auto result = import(
                "v -2.5e0 0 0\n"
                "v +1.0E0 0 0\n"
                "v -2.5 1.05e1 0\n"
                "f 1 2 3\n"
            );

            const auto& mesh = result.mesh;

            return
                mesh.vertexCount() == 3 &&
                mesh.faceCount() == 1 &&
                matchesVector(
                    mesh.vertices()[0],
                    {-2.5, 0, 0}
                ) &&
                matchesVector(
                    mesh.vertices()[1],
                    {1, 0, 0}
                ) &&
                matchesVector(
                    mesh.vertices()[2],
                    {-2.5, 10.5, 0}
                ) &&
                matchesScalar(
                    surfaceArea(mesh),
                    18.375
                );
        });

        tests.run("OBJ preserves double precision", [&]()
        {
            const auto result = import(
                "v 0 0 0\n"
                "v 1.0000000000000002 0 0\n"
                "v 0 1 0\n"
                "f 1 2 3\n"
            );

            return
                result.mesh.vertexCount() == 3 &&
                result.mesh.vertices()[1].x ==
                    1.0000000000000002 &&
                result.mesh.vertices()[1].x != 1.0;
        });

        tests.run("OBJ accepts explicit unit vertex weight", [&]()
        {
            return validateTriangle(
                import(
                    "v 0 0 0 1\n"
                    "v 1 0 0 1.0\n"
                    "v 0 1 0 +1e0\n"
                    "f 1 2 3\n"
                )
            );
        });

        // =====================================================
        // INDEX RESOLUTION
        // =====================================================

        tests.run("OBJ positive indices with explicit sign", [&]()
        {
            return validateTriangle(
                import(
                    TRIANGLE_VERTICES +
                    "f +1 02 +3\n"
                )
            );
        });

        tests.run("OBJ negative indices use current element count", [&]()
        {
            const auto result = import(
                TRIANGLE_VERTICES +
                "f -3 -2 -1\n"
                "v 0 0 1\n"
                "f -4 -2 -1\n"
            );

            return
                result.mesh.vertexCount() == 4 &&
                result.mesh.faceCount() == 2 &&
                result.sourceFaceCount == 2 &&
                matchesFace(
                    result.mesh, 0, {0, 1, 2}
                ) &&
                matchesFace(
                    result.mesh, 1, {0, 2, 3}
                );
        });

        tests.run("OBJ mixed positive and negative indices", [&]()
        {
            return validateTriangle(
                import(
                    TRIANGLE_VERTICES +
                    "f 1 -2 +3\n"
                )
            );
        });

        // =====================================================
        // TEXTURE AND NORMAL REFERENCES
        // =====================================================

        tests.run("OBJ texture coordinates have independent indices", [&]()
        {
            return validateTriangle(
                import(
                    TRIANGLE_VERTICES +
                    "vt 0\n"
                    "vt 1 0\n"
                    "vt 1 1 0\n"
                    "vt 0 1\n"
                    "f 1/4 2/1 3/2\n"
                )
            );
        });

        tests.run("OBJ declared normals do not change winding", [&]()
        {
            return validateTriangle(
                import(
                    TRIANGLE_VERTICES +
                    "vn 0 0 -2\n"
                    "f 1//1 2//1 3//1\n"
                )
            );
        });

        tests.run("OBJ complete negative attribute references", [&]()
        {
            return validateTriangle(
                import(
                    TRIANGLE_VERTICES +
                    ATTRIBUTE_DECLARATIONS +
                    "f -3/-2/-1 -2/-1/-1 -1/-2/-1\n"
                )
            );
        });

        tests.run("OBJ different reference forms across faces", [&]()
        {
            const auto result = import(
                TRIANGLE_VERTICES +
                ATTRIBUTE_DECLARATIONS +
                "f 1 2 3\n"
                "f 1/1 2/2 3/1\n"
                "f 1//1 2//1 3//1\n"
                "f 1/1/1 2/2/1 3/1/1\n"
            );

            if (
                result.sourceFaceCount != 4 ||
                result.mesh.vertexCount() != 3 ||
                result.mesh.faceCount() != 4 ||
                result.triangulatedPolygonCount != 0
            )
            {
                return false;
            }

            for (std::size_t i = 0; i < 4; ++i)
            {
                if (
                    !matchesFace(
                        result.mesh, i, {0, 1, 2}
                    )
                )
                {
                    return false;
                }
            }

            return true;
        });

        // =====================================================
        // METADATA AND CONNECTIVITY
        // =====================================================

        tests.run("OBJ groups and materials preserve global indices", [&]()
        {
            const auto result = import(
                "mtllib nonexistent-material.mtl\n"
                "o FirstObject\n"
                "g FirstGroup\n"
                "s off\n" +
                TRIANGLE_OBJ +
                "o SecondObject\n"
                "g SecondGroup\n"
                "usemtl UnknownMaterial\n"
                "s 1\n"
                "v 0 0 1\n"
                "v 1 0 1\n"
                "v 0 1 1\n"
                "f 4 5 6\n"
            );

            const auto topology =
                analyzeTopology(result.mesh);

            return
                result.mesh.vertexCount() == 6 &&
                result.mesh.faceCount() == 2 &&
                result.sourceFaceCount == 2 &&
                matchesFace(
                    result.mesh, 0, {0, 1, 2}
                ) &&
                matchesFace(
                    result.mesh, 1, {3, 4, 5}
                ) &&
                topology.componentCount == 2;
        });

        tests.run("OBJ coincident positions retain distinct indices", [&]()
        {
            const auto result = import(
                TRIANGLE_VERTICES +
                "v 0 0 0\n"
                "v 1 0 0\n"
                "v 0 0 1\n"
                "f 1 2 3\n"
                "f 4 5 6\n"
            );

            const auto& mesh = result.mesh;

            if (
                mesh.vertexCount() != 6 ||
                mesh.faceCount() != 2
            )
            {
                return false;
            }

            const auto topology =
                analyzeTopology(mesh);

            return
                matchesVector(
                    mesh.vertices()[0],
                    mesh.vertices()[3]
                ) &&
                matchesVector(
                    mesh.vertices()[1],
                    mesh.vertices()[4]
                ) &&
                matchesFace(mesh, 0, {0, 1, 2}) &&
                matchesFace(mesh, 1, {3, 4, 5}) &&
                topology.edges.size() == 6 &&
                topology.boundaryEdgeCount == 6 &&
                topology.twoFaceEdgeCount == 0 &&
                topology.componentCount == 2;
        });

        tests.run("OBJ preserves unreferenced vertices", [&]()
        {
            const auto result = import(
                TRIANGLE_OBJ +
                "v 100 200 300\n"
            );

            const auto box =
                boundingBox(result.mesh);

            return
                result.mesh.vertexCount() == 4 &&
                result.mesh.faceCount() == 1 &&
                box.has_value() &&
                matchesVector(
                    box->maximum,
                    {100, 200, 300}
                );
        });

        tests.run("OBJ preserves duplicate and degenerate triangles", [&]()
        {
            const auto result = import(
                TRIANGLE_VERTICES +
                "v 2 0 0\n"
                "f 1 2 3\n"
                "f 1 2 3\n"
                "f 1 1 2\n"
                "f 1 2 4\n"
            );

            const auto& mesh = result.mesh;

            const auto graphics =
                buildRenderMesh(mesh);

            const auto topology =
                analyzeTopology(mesh);

            return
                result.sourceFaceCount == 4 &&
                result.triangulatedPolygonCount == 0 &&
                mesh.vertexCount() == 4 &&
                mesh.faceCount() == 4 &&
                matchesFace(mesh, 0, {0, 1, 2}) &&
                matchesFace(mesh, 1, {0, 1, 2}) &&
                matchesFace(mesh, 2, {0, 0, 1}) &&
                matchesFace(mesh, 3, {0, 1, 3}) &&
                countDegenerateFaces(mesh, 0.0) == 2 &&
                matchesScalar(surfaceArea(mesh), 1.0) &&
                topology.skippedRepeatedIndexFaceCount == 1 &&
                graphics.skippedFaceCount == 2 &&
                graphics.vertexCount() == 6;
        });

        tests.run("OBJ preserves inconsistent face winding", [&]()
        {
            const auto result = import(
                TRIANGLE_VERTICES +
                "v 0 -1 0\n"
                "f 1 2 3\n"
                "f 1 2 4\n"
            );

            const auto topology =
                analyzeTopology(result.mesh);

            return
                result.mesh.faceCount() == 2 &&
                topology.componentCount == 1 &&
                topology.twoFaceEdgeCount == 1 &&
                topology.inconsistentWindingEdgeCount == 1;
        });

        // =====================================================
        // POLYGON TRIANGULATION
        // =====================================================

        tests.run("OBJ square geometry topology and graphics", [&]()
        {
            return validateSquare(
                import(SQUARE_OBJ)
            );
        });

        tests.run("OBJ face buffers reset between polygons and triangles", [&]()
        {
            const auto result = import(
                SQUARE_VERTICES +
                "f 1 2 3 4\n"
                "f -1 -2 -3\n"
                "f 1 4 3 2\n"
                "f 3 2 1\n"
            );
            const auto& mesh = result.mesh;
            return result.sourceFaceCount == 4 &&
                   result.triangulatedPolygonCount == 2 &&
                   mesh.faceCount() == 6 &&
                   matchesFace(mesh, 0, {0, 1, 2}) &&
                   matchesFace(mesh, 1, {0, 2, 3}) &&
                   matchesFace(mesh, 2, {3, 2, 1}) &&
                   matchesFace(mesh, 3, {0, 3, 2}) &&
                   matchesFace(mesh, 4, {0, 2, 1}) &&
                   matchesFace(mesh, 5, {2, 1, 0});
        });

        tests.run("OBJ short face cannot reuse previous indices", [&]()
        {
            try
            {
                (void)import(SQUARE_VERTICES + "f 1 2 3 4\nf 1 2\n");
            }
            catch (const std::runtime_error&)
            {
                return true;
            }
            return false;
        });

        tests.run("OBJ clockwise polygon preserves winding", [&]()
        {
            const auto result = import(
                SQUARE_VERTICES +
                "f 1 4 3 2\n"
            );

            const auto& mesh = result.mesh;

            if (mesh.faceCount() != 2)
            {
                return false;
            }

            const auto n0 =
                faceUnitNormal(mesh, 0);

            const auto n1 =
                faceUnitNormal(mesh, 1);

            return
                result.sourceFaceCount == 1 &&
                result.triangulatedPolygonCount == 1 &&
                matchesFace(mesh, 0, {0, 3, 2}) &&
                matchesFace(mesh, 1, {0, 2, 1}) &&
                n0.has_value() &&
                n1.has_value() &&
                matchesVector(*n0, {0, 0, -1}) &&
                matchesVector(*n1, {0, 0, -1}) &&
                matchesScalar(
                    surfaceArea(mesh), 100.0
                );
        });

        tests.run("OBJ convex pentagon produces three triangles", [&]()
        {
            const auto result = import(
                "v 0 0 0\n"
                "v 2 0 0\n"
                "v 3 1 0\n"
                "v 1 3 0\n"
                "v 0 2 0\n"
                "f 1 2 3 4 5\n"
            );

            const auto& mesh = result.mesh;

            const auto topology =
                analyzeTopology(mesh);

            return
                result.sourceFaceCount == 1 &&
                result.triangulatedPolygonCount == 1 &&
                mesh.vertexCount() == 5 &&
                mesh.faceCount() == 3 &&
                matchesFace(mesh, 0, {0, 1, 2}) &&
                matchesFace(mesh, 1, {0, 2, 3}) &&
                matchesFace(mesh, 2, {0, 3, 4}) &&
                matchesScalar(surfaceArea(mesh), 6.0) &&
                topology.edges.size() == 7 &&
                topology.boundaryEdgeCount == 5 &&
                topology.twoFaceEdgeCount == 2 &&
                topology.inconsistentWindingEdgeCount == 0 &&
                topology.componentCount == 1;
        });

        tests.run("OBJ tilted planar polygon in three dimensions", [&]()
        {
            const auto result = import(
                "v 0 0 0\n"
                "v 3 0 3\n"
                "v 3 4 3\n"
                "v 0 4 0\n"
                "f 1 2 3 4\n"
            );

            const auto& mesh = result.mesh;

            if (mesh.faceCount() != 2)
            {
                return false;
            }

            const double component =
                1.0 / std::sqrt(2.0);

            const Vector3 expected{
                -component, 0, component
            };

            const auto n0 =
                faceUnitNormal(mesh, 0);

            const auto n1 =
                faceUnitNormal(mesh, 1);

            return
                n0.has_value() &&
                n1.has_value() &&
                matchesVector(*n0, expected) &&
                matchesVector(*n1, expected) &&
                matchesScalar(
                    surfaceArea(mesh),
                    12.0 * std::sqrt(2.0)
                );
        });

        // =====================================================
        // NUMERICAL POLYGON VALIDATION
        // =====================================================

        tests.run("OBJ accepts deviation within planarity tolerance", [&]()
        {
            const auto result = import(
                "v 0 0 0\n"
                "v 10 0 0\n"
                "v 10 10 0\n"
                "v 0 10 5e-10\n"
                "f 1 2 3 4\n"
            );

            return
                result.mesh.vertexCount() == 4 &&
                result.mesh.faceCount() == 2 &&
                result.triangulatedPolygonCount == 1 &&
                result.mesh.vertices()[3].z == 5e-10;
        });

        tests.run("OBJ validates extremely small convex polygon", [&]()
        {
            const auto result = import(
                "v 0 0 0\n"
                "v 1e-200 0 0\n"
                "v 1e-200 1e-200 0\n"
                "v 0 1e-200 0\n"
                "f 1 2 3 4\n"
            );

            // Validate import only. Physical face
            // areas may underflow in later calculations.
            return
                result.mesh.vertexCount() == 4 &&
                result.mesh.faceCount() == 2 &&
                result.triangulatedPolygonCount == 1 &&
                result.mesh.vertices()[2].x == 1e-200;
        });

        tests.run("OBJ validates extremely large convex polygon", [&]()
        {
            const auto result = import(
                "v 0 0 0\n"
                "v 1e200 0 0\n"
                "v 1e200 1e200 0\n"
                "v 0 1e200 0\n"
                "f 1 2 3 4\n"
            );

            // Import validity is independent of
            // representability in downstream algorithms.
            return
                result.mesh.vertexCount() == 4 &&
                result.mesh.faceCount() == 2 &&
                result.triangulatedPolygonCount == 1 &&
                result.mesh.vertices()[2].x == 1e200;
        });

        tests.run("OBJ polygon validation is translation invariant", [&]()
        {
            const auto result = import(
                "v 1000000000000 1000000000000 0\n"
                "v 1000000000010 1000000000000 0\n"
                "v 1000000000010 1000000000010 0\n"
                "v 1000000000000 1000000000010 0\n"
                "f 1 2 3 4\n"
            );

            const auto box =
                boundingBox(result.mesh);

            return
                result.mesh.faceCount() == 2 &&
                box.has_value() &&
                matchesVector(
                    box->dimensions(),
                    {10, 10, 0}
                ) &&
                matchesScalar(
                    surfaceArea(result.mesh),
                    100.0
                );
        });

        // =====================================================
        // COMPLETE INTEGRATION AND FILESYSTEM
        // =====================================================

        tests.run("OBJ cube full geometry topology and rendering", [&]()
        {
            return validateCube(
                import(CUBE_OBJ)
            );
        });

        tests.run("OBJ import from path containing spaces", [&]()
        {
            const auto path =
                temporary.path() /
                "reference triangle.obj";

            writeText(path, TRIANGLE_OBJ);

            return validateTriangle(
                readObj(path)
            );
        });

        tests.run("OBJ non-ASCII comment content is ignored", [&]()
        {
            return validateTriangle(
                import(
                    "# caf\xC3\xA9\n" +
                    TRIANGLE_OBJ
                )
            );
        });

        tests.run("OBJ accepts narrow polygon above convexity threshold", [&]()
        {
            const auto result = import(
                "v 0 0 0\n"
                "v 1 0 0\n"
                "v 1 2e-12 0\n"
                "v 0 2e-12 0\n"
                "f 1 2 3 4\n"
            );

            return
                result.mesh.faceCount() == 2 &&
                result.triangulatedPolygonCount == 1 &&
                result.mesh.vertices()[2].y == 2e-12 &&
                matchesScalar(
                    surfaceArea(result.mesh),
                    2e-12,
                    1e-24
                );
        });

        // =====================================================
        // INVALID INPUT FIXTURES
        // =====================================================

        const std::vector<InvalidObjCase> invalidCases{

            // Empty geometry and invalid vertex declarations.

            {
                "Reject empty OBJ file",
                "",
                "OBJ file contains no faces"
            },
            {
                "Reject OBJ without faces",
                TRIANGLE_VERTICES,
                "OBJ file contains no faces"
            },
            {
                "Reject missing vertex coordinate",
                "v 1 2\n",
                "Missing numeric value"
            },
            {
                "Reject extra vertex coordinate",
                "v 1 2 3 1 0\n",
                "Unexpected data after vertex coordinates"
            },
            {
                "Reject zero homogeneous weight",
                "v 1 2 3 0\n",
                "Only vertex weight w = 1"
            },
            {
                "Reject unsupported homogeneous weight",
                "v 1 2 3 2\n",
                "Only vertex weight w = 1"
            },
            {
                "Reject NaN vertex coordinate",
                "v nan 0 0\n",
                "Non-finite numeric value"
            },
            {
                "Reject infinite vertex coordinate",
                "v inf 0 0\n",
                "Non-finite numeric value"
            },
            {
                "Reject partially numeric coordinate",
                "v 12abc 0 0\n",
                "Invalid numeric value"
            },
            {
                "Reject decimal comma",
                "v 1,5 0 0\n",
                "Invalid numeric value"
            },
            {
                "Reject numeric overflow",
                "v 1e9999 0 0\n",
                "outside the double range"
            },
            {
                "Reject numeric underflow",
                "v 1e-9999 0 0\n",
                "outside the double range"
            },
            {
                "Reject malformed numeric sign",
                "v +-1 0 0\n",
                "Invalid numeric sign"
            },

            // Invalid texture and normal declarations.

            {
                "Reject empty texture coordinate",
                "vt\n",
                "requires at least one component"
            },
            {
                "Reject excessive texture components",
                "vt 1 2 3 4\n",
                "Too many texture coordinate components"
            },
            {
                "Reject non-finite texture coordinate",
                "vt nan 0\n",
                "Non-finite numeric value"
            },
            {
                "Reject incomplete normal",
                "vn 0 1\n",
                "Missing numeric value"
            },
            {
                "Reject excessive normal components",
                "vn 0 0 1 2\n",
                "Unexpected data after normal coordinates"
            },
            {
                "Reject non-finite normal",
                "vn 0 0 -inf\n",
                "Non-finite numeric value"
            },

            // Invalid position indices and face structure.

            {
                "Reject empty face",
                TRIANGLE_VERTICES + "f\n",
                "Face requires at least three vertices"
            },
            {
                "Reject face containing two vertices",
                TRIANGLE_VERTICES + "f 1 2\n",
                "Face requires at least three vertices"
            },
            {
                "Reject zero position index",
                TRIANGLE_VERTICES + "f 0 2 3\n",
                "OBJ indices cannot be zero"
            },
            {
                "Reject negative zero index",
                TRIANGLE_VERTICES + "f -0 2 3\n",
                "OBJ indices cannot be zero"
            },
            {
                "Reject positive index out of range",
                TRIANGLE_VERTICES + "f 1 2 4\n",
                "Position index is out of range"
            },
            {
                "Reject negative index out of range",
                TRIANGLE_VERTICES + "f -4 -2 -1\n",
                "Position index is out of range"
            },
            {
                "Reject forward position reference",
                TRIANGLE_VERTICES +
                "f 1 2 4\n"
                "v 0 0 1\n",
                "OBJ line 4: Position index is out of range"
            },
            {
                "Reject index above INT64_MAX",
                TRIANGLE_VERTICES +
                "f 9223372036854775808 2 3\n",
                "outside the signed 64-bit range"
            },
            {
                "Reject index below INT64_MIN",
                TRIANGLE_VERTICES +
                "f -9223372036854775809 2 3\n",
                "outside the signed 64-bit range"
            },
            {
                "Reject INT64_MIN safely",
                TRIANGLE_VERTICES +
                "f -9223372036854775808 2 3\n",
                "Position index is out of range"
            },
            {
                "Reject noninteger index",
                TRIANGLE_VERTICES + "f 1.5 2 3\n",
                "Invalid integer index"
            },
            {
                "Reject malformed integer sign",
                TRIANGLE_VERTICES + "f +-1 2 3\n",
                "Invalid index sign"
            },

            // Invalid attribute references.

            {
                "Reject missing position reference",
                TRIANGLE_VERTICES +
                ATTRIBUTE_DECLARATIONS +
                "f /1/1 2/2/1 3/1/1\n",
                "Missing face reference index"
            },
            {
                "Reject missing texture reference",
                TRIANGLE_VERTICES +
                ATTRIBUTE_DECLARATIONS +
                "f 1/ 2/2 3/1\n",
                "Missing face reference index"
            },
            {
                "Reject missing normal reference",
                TRIANGLE_VERTICES +
                ATTRIBUTE_DECLARATIONS +
                "f 1// 2//1 3//1\n",
                "Missing face reference index"
            },
            {
                "Reject excessive reference fields",
                TRIANGLE_VERTICES +
                ATTRIBUTE_DECLARATIONS +
                "f 1/1/1/1 2/2/1 3/1/1\n",
                "Too many fields in face reference"
            },
            {
                "Reject positive texture index out of range",
                TRIANGLE_VERTICES +
                ATTRIBUTE_DECLARATIONS +
                "f 1/3 2/2 3/1\n",
                "Texture index is out of range"
            },
            {
                "Reject negative texture index out of range",
                TRIANGLE_VERTICES +
                ATTRIBUTE_DECLARATIONS +
                "f 1/-3 2/-1 3/-2\n",
                "Texture index is out of range"
            },
            {
                "Reject positive normal index out of range",
                TRIANGLE_VERTICES +
                ATTRIBUTE_DECLARATIONS +
                "f 1//2 2//1 3//1\n",
                "Normal index is out of range"
            },
            {
                "Reject negative normal index out of range",
                TRIANGLE_VERTICES +
                ATTRIBUTE_DECLARATIONS +
                "f 1//-2 2//-1 3//-1\n",
                "Normal index is out of range"
            },
            {
                "Reject mixed reference forms within a face",
                TRIANGLE_VERTICES +
                ATTRIBUTE_DECLARATIONS +
                "f 1 2/2 3//1\n",
                "Mixed face reference forms"
            },

            // Unsupported directives and textual encoding.

            {
                "Reject unknown OBJ directive",
                TRIANGLE_OBJ + "unknown data\n",
                "Unsupported OBJ directive: unknown"
            },
            {
                "Reject point geometry",
                TRIANGLE_OBJ + "p 1\n",
                "Unsupported OBJ directive: p"
            },
            {
                "Reject line geometry",
                TRIANGLE_OBJ + "l 1 2\n",
                "Unsupported OBJ directive: l"
            },
            {
                "Reject curve geometry",
                TRIANGLE_OBJ + "curv 0 1 1 2 3\n",
                "Unsupported OBJ directive: curv"
            },
            {
                "Reject parametric surface geometry",
                TRIANGLE_OBJ + "surf 0 1 0 1 1 2 3\n",
                "Unsupported OBJ directive: surf"
            },
            {
                "Reject UTF-8 byte order mark",
                "\xEF\xBB\xBF" + TRIANGLE_OBJ,
                "Invalid ASCII character"
            },
            {
                "Reject line continuation",
                TRIANGLE_VERTICES +
                "f 1 2 \\\n3\n",
                "Line continuation is not supported"
            },
            {
                "Reject non-ASCII directive content",
                "o caf\xC3\xA9\n" + TRIANGLE_OBJ,
                "Invalid ASCII character"
            },
            {
                "Reject embedded null character",
                std::string("v 0\0 0 0\n", 9) +
                TRIANGLE_OBJ,
                "Invalid ASCII character"
            },
            {
                "Reject uppercase geometric directive",
                TRIANGLE_OBJ + "V 0 0 1\n",
                "Unsupported OBJ directive: V"
            },

            // Unsupported polygon geometry.

            {
                "Reject concave polygon",
                "v 0 0 0\n"
                "v 2 0 0\n"
                "v 2 2 0\n"
                "v 1 0.5 0\n"
                "v 0 2 0\n"
                "f 1 2 3 4 5\n",
                "Polygon is not strictly convex and simple"
            },
            {
                "Reject self-intersecting quadrilateral",
                SQUARE_VERTICES +
                "f 1 3 2 4\n",
                "Polygon is not strictly convex and simple"
            },
            {
                "Reject self-intersecting star polygon",
                "v 0 0 0\n"
                "v 2 0 0\n"
                "v 3 1 0\n"
                "v 1 3 0\n"
                "v 0 2 0\n"
                "f 1 3 5 2 4\n",
                "Polygon is not strictly convex and simple"
            },
            {
                "Reject deviation above planarity tolerance",
                "v 0 0 0\n"
                "v 10 0 0\n"
                "v 10 10 0\n"
                "v 0 10 2e-9\n"
                "f 1 2 3 4\n",
                "Non-planar polygon"
            },
            {
                "Reject collinear reference vertices",
                "v 0 0 0\n"
                "v 1 0 0\n"
                "v 2 0 0\n"
                "v 0 2 0\n"
                "f 1 2 3 4\n",
                "Polygon has a degenerate reference plane"
            },
            {
                "Reject collinear boundary vertex",
                "v 0 0 0\n"
                "v 2 0 0\n"
                "v 2 2 0\n"
                "v 1 2 0\n"
                "v 0 2 0\n"
                "f 1 2 3 4 5\n",
                "Polygon is not strictly convex and simple"
            },
            {
                "Reject repeated polygon index",
                SQUARE_VERTICES +
                "f 1 2 3 4 1\n",
                "Polygon is not strictly convex and simple"
            },
            {
                "Reject coincident polygon corners",
                SQUARE_VERTICES +
                "v 0 0 0\n"
                "f 1 2 3 4 5\n",
                "Polygon is not strictly convex and simple"
            },
            {
                "Reject polygon with zero extent",
                "v 0 0 0\n"
                "v 0 0 0\n"
                "v 0 0 0\n"
                "v 0 0 0\n"
                "f 1 2 3 4\n",
                "Polygon has zero geometric extent"
            },
            {
                "Reject polygon below convexity threshold",
                "v 0 0 0\n"
                "v 1 0 0\n"
                "v 1 5e-13 0\n"
                "v 0 5e-13 0\n"
                "f 1 2 3 4\n",
                "Polygon has a degenerate reference plane"
            },
            {
                "Reject polygon displacement overflow",
                "v -1e308 0 0\n"
                "v 1e308 0 0\n"
                "v 1e308 1 0\n"
                "v -1e308 1 0\n"
                "f 1 2 3 4\n",
                "Polygon displacement exceeds the numeric range"
            }
        };

        for (const auto& test : invalidCases)
        {
            tests.run(test.name, [&]()
            {
                // Keep fixture writing outside rejects()
                // so a write error cannot pass the test.
                writeText(
                    fixturePath,
                    test.content
                );

                return rejects(
                    [&]()
                    {
                        return readObj(fixturePath);
                    },
                    test.expectedMessage
                );
            });
        }

        // =====================================================
        // FILESYSTEM ERROR
        // =====================================================

        tests.run("Reject nonexistent OBJ file", [&]()
        {
            return rejects(
                [&]()
                {
                    return readObj(
                        temporary.path() /
                        "nonexistent.obj"
                    );
                },
                "Unable to open OBJ file"
            );
        });

        return tests.finish();
    }
    catch (const std::exception& error)
    {
        std::cerr
            << "OBJ test setup failed: "
            << error.what() << '\n';

        return EXIT_FAILURE;
    }
}