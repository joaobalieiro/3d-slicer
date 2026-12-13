#include <array>
#include <string>
#include <string_view>
#include <vector>

#include "ImportTestSupport.hpp"

#include "io/MeshLoader.hpp"
#include "io/StlReader.hpp"
#include "io/ObjReader.hpp"

using namespace slicer::tests;

using slicer::geometry::Mesh;

using slicer::io::loadMesh;
using slicer::io::MeshFormat;
using slicer::io::MeshLoadResult;

using slicer::io::readStl;
using slicer::io::StlFormat;

using slicer::io::readObj;

namespace
{
    // =========================================================
    // CONTROLLED SOURCE FILES
    // =========================================================

    const std::string ASCII_STL =
        "solid reference\n"
        "facet normal 0 0 1\n"
        "outer loop\n"
        "vertex 0 0 0\n"
        "vertex 1 0 0\n"
        "vertex 0 1 0\n"
        "endloop\n"
        "endfacet\n"
        "endsolid reference\n";

    const std::string TRIANGLE_OBJ =
        "v 0 0 0\n"
        "v 1 0 0\n"
        "v 0 1 0\n"
        "f 1 2 3\n";

    // Two source faces: one quadrilateral and
    // one triangle, producing three triangles.
    const std::string MIXED_OBJ =
        "v 0 0 0\n"
        "v 10 0 0\n"
        "v 10 10 0\n"
        "v 0 10 0\n"
        "f 1 2 3 4\n"
        "f 1 2 3\n";

    constexpr std::size_t HEADER_SIZE = 84;
    constexpr std::size_t RECORD_SIZE = 50;

    // =========================================================
    // INDEPENDENT BINARY STL FIXTURE
    // =========================================================

    Bytes makeBinaryTriangle(
        bool nonzeroAttribute = true,
        std::string_view header = "Reference binary STL"
    )
    {
        Bytes bytes(
            HEADER_SIZE + RECORD_SIZE,
            0
        );

        for (
            std::size_t i = 0;
            i < header.size() && i < 80;
            ++i
        )
        {
            bytes[i] =
                static_cast<std::uint8_t>(
                    header[i]
                );
        }

        // Triangle count = 1, little-endian.
        bytes[80] = 0x01;

        // IEEE 754 representation of 1.0f:
        // hexadecimal 0x3F800000.
        //
        // The remaining components are already zero.

        // Normal Z = 1.
        bytes[HEADER_SIZE + 10] = 0x80;
        bytes[HEADER_SIZE + 11] = 0x3f;

        // Second vertex X = 1.
        bytes[HEADER_SIZE + 26] = 0x80;
        bytes[HEADER_SIZE + 27] = 0x3f;

        // Third vertex Y = 1.
        bytes[HEADER_SIZE + 42] = 0x80;
        bytes[HEADER_SIZE + 43] = 0x3f;

        if (nonzeroAttribute)
        {
            // Nonzero high byte of the 16-bit
            // binary attribute field.
            bytes[HEADER_SIZE + 49] = 0x80;
        }

        return bytes;
    }

    // =========================================================
    // EXACT MESH COMPARISON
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

        // MeshLoader must preserve the exact numerical
        // coordinates produced by specialized readers.
        for (
            std::size_t i = 0;
            i < first.vertexCount();
            ++i
        )
        {
            const auto& a =
                first.vertices()[i];

            const auto& b =
                second.vertices()[i];

            if (
                a.x != b.x ||
                a.y != b.y ||
                a.z != b.z
            )
            {
                return false;
            }
        }

        // Preserve the original face ordering
        // and every position index.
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

    // =========================================================
    // STANDARDIZED RESULT VALIDATION
    // =========================================================

    bool validateLoadedTriangle(
        const MeshLoadResult& result,
        MeshFormat expectedFormat,
        std::size_t expectedAttributeCount = 0
    )
    {
        const auto& mesh = result.mesh;

        if (
            result.format != expectedFormat ||
            result.sourceFaceCount != 1 ||
            result.triangulatedPolygonCount != 0 ||
            result.nonZeroAttributeCount !=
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
            matchesFace(mesh, 0, {0, 1, 2});
    }

    bool validateStlDelegation(
        const fs::path& path,
        MeshFormat expectedFormat,
        std::size_t expectedAttributeCount
    )
    {
        const auto direct =
            readStl(path);

        const auto common =
            loadMesh(path);

        const StlFormat expectedStlFormat =
            expectedFormat == MeshFormat::StlBinary
                ? StlFormat::Binary
                : StlFormat::Ascii;

        return
            direct.format == expectedStlFormat &&
            validateLoadedTriangle(
                common,
                expectedFormat,
                expectedAttributeCount
            ) &&
            common.sourceFaceCount ==
                direct.mesh.faceCount() &&
            common.nonZeroAttributeCount ==
                direct.nonZeroAttributeCount &&
            sameMesh(common.mesh, direct.mesh);
    }

    bool validateObjDelegation(
        const fs::path& path
    )
    {
        const auto direct =
            readObj(path);

        const auto common =
            loadMesh(path);

        return
            common.format == MeshFormat::Obj &&
            common.sourceFaceCount == 2 &&
            common.triangulatedPolygonCount == 1 &&
            common.nonZeroAttributeCount == 0 &&
            common.mesh.vertexCount() == 4 &&
            common.mesh.faceCount() == 3 &&
            matchesFace(
                common.mesh, 0, {0, 1, 2}
            ) &&
            matchesFace(
                common.mesh, 1, {0, 2, 3}
            ) &&
            matchesFace(
                common.mesh, 2, {0, 1, 2}
            ) &&
            common.sourceFaceCount ==
                direct.sourceFaceCount &&
            common.triangulatedPolygonCount ==
                direct.triangulatedPolygonCount &&
            sameMesh(common.mesh, direct.mesh);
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
}

/**
 * @brief Validates the common mesh loading interface.
 *
 * Checks reader dispatch, case-insensitive extensions,
 * exact mesh preservation, standardized metadata and
 * exception propagation.
 */
int main()
{
    try
    {
        const TemporaryDirectory temporary(
            "slicer-loader-tests"
        );

        TestRunner tests;

        // =====================================================
        // SUPPORTED EXTENSIONS AND READER DISPATCH
        // =====================================================

        const std::array<std::string_view, 3>
            stlExtensions{
                ".stl",
                ".STL",
                ".StL"
            };

        for (const auto extension : stlExtensions)
        {
            tests.run(
                "MeshLoader ASCII STL " +
                std::string(extension),
                [&]()
                {
                    const auto path =
                        temporary.path() /
                        (
                            "ascii" +
                            std::string(extension)
                        );

                    writeText(path, ASCII_STL);

                    return validateStlDelegation(
                        path,
                        MeshFormat::StlAscii,
                        0
                    );
                }
            );

            tests.run(
                "MeshLoader binary STL " +
                std::string(extension),
                [&]()
                {
                    const auto path =
                        temporary.path() /
                        (
                            "binary" +
                            std::string(extension)
                        );

                    writeBinary(
                        path,
                        makeBinaryTriangle()
                    );

                    return validateStlDelegation(
                        path,
                        MeshFormat::StlBinary,
                        1
                    );
                }
            );
        }

        const std::array<std::string_view, 3>
            objExtensions{
                ".obj",
                ".OBJ",
                ".ObJ"
            };

        for (const auto extension : objExtensions)
        {
            tests.run(
                "MeshLoader OBJ " +
                std::string(extension),
                [&]()
                {
                    const auto path =
                        temporary.path() /
                        (
                            "mixed" +
                            std::string(extension)
                        );

                    writeText(path, MIXED_OBJ);

                    return validateObjDelegation(path);
                }
            );
        }

        // =====================================================
        // FORMAT-SPECIFIC METADATA
        // =====================================================

        tests.run("MeshLoader binary STL with zero attributes", [&]()
        {
            const auto path =
                temporary.path() / "zero-attribute.stl";

            writeBinary(
                path,
                makeBinaryTriangle(false)
            );

            return validateStlDelegation(
                path,
                MeshFormat::StlBinary,
                0
            );
        });

        tests.run("MeshLoader binary STL with solid header", [&]()
        {
            const auto path =
                temporary.path() / "solid-header.stl";

            writeBinary(
                path,
                makeBinaryTriangle(
                    true,
                    "solid binary reference"
                )
            );

            return validateStlDelegation(
                path,
                MeshFormat::StlBinary,
                1
            );
        });

        tests.run("MeshLoader OBJ without polygon triangulation", [&]()
        {
            const auto path =
                temporary.path() / "triangle.obj";

            writeText(path, TRIANGLE_OBJ);

            return validateLoadedTriangle(
                loadMesh(path),
                MeshFormat::Obj
            );
        });

        // =====================================================
        // FILESYSTEM PATH HANDLING
        // =====================================================

        tests.run("MeshLoader path containing spaces", [&]()
        {
            const auto path =
                temporary.path() /
                "reference model.STL";

            writeText(path, ASCII_STL);

            return validateStlDelegation(
                path,
                MeshFormat::StlAscii,
                0
            );
        });

        tests.run("MeshLoader Unicode filesystem path", [&]()
        {
            // Construct a UTF-8 path independently
            // of the active Windows code page.
            const auto path =
                temporary.path() /
                fs::path(u8"pe\u00E7a.OBJ");

            writeText(path, TRIANGLE_OBJ);

            return validateLoadedTriangle(
                loadMesh(path),
                MeshFormat::Obj
            );
        });

        // =====================================================
        // UNSUPPORTED EXTENSIONS
        // =====================================================

        const std::array<std::string_view, 4>
            unsupportedNames{
                "model.ply",
                "model",
                "model.stl.txt",
                ".obj"
            };

        for (const auto name : unsupportedNames)
        {
            tests.run(
                "Reject unsupported filename " +
                std::string(name),
                [&]()
                {
                    const auto path =
                        temporary.path() /
                        std::string(name);

                    // Valid OBJ content must not cause
                    // unsupported extensions to be accepted.
                    writeText(path, TRIANGLE_OBJ);

                    return rejects(
                        [&]()
                        {
                            return loadMesh(path);
                        },
                        "Unsupported mesh file extension"
                    );
                }
            );
        }

        tests.run("Reject filename with trailing dot", [&]()
        {
            // No file creation is required. The extension
            // must be rejected before opening the file.
            return rejects(
                [&]()
                {
                    return loadMesh(
                        temporary.path() / "model."
                    );
                },
                "Unsupported mesh file extension"
            );
        });

        tests.run("Reject missing file with unsupported extension", [&]()
        {
            return rejects(
                [&]()
                {
                    return loadMesh(
                        temporary.path() / "missing.3mf"
                    );
                },
                "Unsupported mesh file extension"
            );
        });

        // =====================================================
        // MISSING FILES WITH SUPPORTED EXTENSIONS
        // =====================================================

        tests.run("Reject missing STL through MeshLoader", [&]()
        {
            return rejects(
                [&]()
                {
                    return loadMesh(
                        temporary.path() / "missing.stl"
                    );
                },
                "Unable to open STL file"
            );
        });

        tests.run("Reject missing OBJ through MeshLoader", [&]()
        {
            return rejects(
                [&]()
                {
                    return loadMesh(
                        temporary.path() / "missing.obj"
                    );
                },
                "Unable to open OBJ file"
            );
        });

        // =====================================================
        // EXTENSION AND CONTENT MISMATCH
        // =====================================================

        tests.run("Reject OBJ content with STL extension", [&]()
        {
            const auto path =
                temporary.path() / "wrong-format.stl";

            writeText(path, TRIANGLE_OBJ);

            return rejects(
                [&]()
                {
                    return loadMesh(path);
                },
                "Unsupported or malformed STL representation"
            );
        });

        tests.run("Reject STL content with OBJ extension", [&]()
        {
            const auto path =
                temporary.path() / "wrong-format.obj";

            writeText(path, ASCII_STL);

            return rejects(
                [&]()
                {
                    return loadMesh(path);
                },
                "Unsupported OBJ directive: solid"
            );
        });

        // =====================================================
        // EXACT ERROR MESSAGE PROPAGATION
        // =====================================================

        tests.run("MeshLoader preserves OBJ parser error message", [&]()
        {
            const auto path =
                temporary.path() / "invalid-index.obj";

            writeText(
                path,
                "v 0 0 0\n"
                "v 1 0 0\n"
                "v 0 1 0\n"
                "f 1 2 4\n"
            );

            const auto directError = errorMessage(
                [&]()
                {
                    return readObj(path);
                }
            );

            const auto commonError = errorMessage(
                [&]()
                {
                    return loadMesh(path);
                }
            );

            return
                directError ==
                    "OBJ line 4: Position index is out of range." &&
                commonError == directError;
        });

        tests.run("MeshLoader preserves ASCII STL error message", [&]()
        {
            const auto path =
                temporary.path() / "incomplete.stl";

            writeText(
                path,
                "solid incomplete\n"
            );

            const auto directError = errorMessage(
                [&]()
                {
                    return readStl(path);
                }
            );

            const auto commonError = errorMessage(
                [&]()
                {
                    return loadMesh(path);
                }
            );

            return
                directError.find(
                    "ASCII STL line 2: Unexpected end of file"
                ) != std::string::npos &&
                commonError == directError;
        });

        tests.run("MeshLoader preserves binary STL error message", [&]()
        {
            const auto path =
                temporary.path() / "nonfinite.stl";

            auto bytes =
                makeBinaryTriangle();

            // Replace first vertex X with quiet NaN:
            // IEEE 754 bits 0x7FC00000.
            bytes[HEADER_SIZE + 12] = 0x00;
            bytes[HEADER_SIZE + 13] = 0x00;
            bytes[HEADER_SIZE + 14] = 0xc0;
            bytes[HEADER_SIZE + 15] = 0x7f;

            writeBinary(path, bytes);

            const auto directError = errorMessage(
                [&]()
                {
                    return readStl(path);
                }
            );

            const auto commonError = errorMessage(
                [&]()
                {
                    return loadMesh(path);
                }
            );

            return
                directError.find(
                    "Binary STL triangle 1: Non-finite vertex coordinate"
                ) != std::string::npos &&
                commonError == directError;
        });

        tests.run("Default mesh loading result is initialized", [&]()
        {
            // Default construction must not imply that
            // a successful file import has occurred.
            const MeshLoadResult result;

            return
                result.format == MeshFormat::Unknown &&
                result.mesh.vertexCount() == 0 &&
                result.mesh.faceCount() == 0 &&
                result.sourceFaceCount == 0 &&
                result.triangulatedPolygonCount == 0 &&
                result.nonZeroAttributeCount == 0;
        });

        return tests.finish();
    }
    catch (const std::exception& error)
    {
        std::cerr
            << "MeshLoader test setup failed: "
            << error.what() << '\n';

        return EXIT_FAILURE;
    }
}