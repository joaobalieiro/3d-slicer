#include <array>
#include <bit>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

#include "io/StlReader.hpp"
#include "geometry/MeshGeometry.hpp"
#include "geometry/MeshTopology.hpp"
#include "geometry/MeshPrimitives.hpp"
#include "render/RenderMesh.hpp"

namespace fs = std::filesystem;

using slicer::geometry::Mesh;
using slicer::geometry::VertexIndex;

using slicer::geometry::makeCube;
using slicer::geometry::faceArea;
using slicer::geometry::faceUnitNormal;
using slicer::geometry::surfaceArea;
using slicer::geometry::boundingBox;
using slicer::geometry::countDegenerateFaces;
using slicer::geometry::analyzeTopology;
using slicer::geometry::adjacentFaces;

using slicer::math::Vector3;
using slicer::math::dot;

using slicer::io::StlFormat;
using slicer::io::StlImportResult;
using slicer::io::readStl;

using slicer::render::buildRenderMesh;

namespace
{
    using Bytes = std::vector<std::uint8_t>;

    constexpr double TEST_EPSILON = 1e-9;

    constexpr std::size_t HEADER_SIZE = 84;
    constexpr std::size_t RECORD_SIZE = 50;

    // =========================================================
    // TEMPORARY FILE MANAGEMENT
    // =========================================================

    class TemporaryDirectory
    {
    public:
        TemporaryDirectory()
        {
            const auto base = fs::temp_directory_path();

            const auto timestamp =
                std::chrono::steady_clock::now()
                    .time_since_epoch()
                    .count();

            // Directory creation is used to obtain exclusive
            // ownership, rather than checking existence first.
            for (int attempt = 0; attempt < 100; ++attempt)
            {
                const auto candidate =
                    base /
                    (
                        "slicer-stl-tests-" +
                        std::to_string(timestamp) +
                        "-" +
                        std::to_string(attempt)
                    );

                std::error_code error;

                if (fs::create_directory(candidate, error))
                {
                    m_path = candidate;
                    return;
                }

                if (error)
                {
                    throw fs::filesystem_error(
                        "Unable to create test directory",
                        candidate,
                        error
                    );
                }
            }

            throw std::runtime_error(
                "Unable to obtain a unique test directory."
            );
        }

        TemporaryDirectory(
            const TemporaryDirectory&
        ) = delete;

        TemporaryDirectory& operator=(
            const TemporaryDirectory&
        ) = delete;

        ~TemporaryDirectory() noexcept
        {
            std::error_code error;

            fs::remove_all(m_path, error);

            if (error)
            {
                std::cerr
                    << "Warning: temporary test directory "
                    << "could not be removed: "
                    << m_path << '\n';
            }
        }

        const fs::path& path() const noexcept
        {
            return m_path;
        }

    private:
        fs::path m_path;
    };

    void writeText(
        const fs::path& path,
        std::string_view content
    )
    {
        std::ofstream file(
            path,
            std::ios::binary | std::ios::trunc
        );

        if (!file)
        {
            throw std::runtime_error(
                "Unable to create ASCII test fixture."
            );
        }

        // Binary mode preserves the exact newline sequences.
        if (!content.empty())
        {
            file.write(
                content.data(),
                static_cast<std::streamsize>(content.size())
            );
        }

        file.close();

        if (!file)
        {
            throw std::runtime_error(
                "Unable to write ASCII test fixture."
            );
        }
    }

    void writeBinary(
        const fs::path& path,
        const Bytes& bytes
    )
    {
        std::ofstream file(
            path,
            std::ios::binary | std::ios::trunc
        );

        if (!file)
        {
            throw std::runtime_error(
                "Unable to create binary test fixture."
            );
        }

        if (!bytes.empty())
        {
            file.write(
                reinterpret_cast<const char*>(bytes.data()),
                static_cast<std::streamsize>(bytes.size())
            );
        }

        file.close();

        if (!file)
        {
            throw std::runtime_error(
                "Unable to write binary test fixture."
            );
        }
    }

    // =========================================================
    // GENERAL TEST HELPERS
    // =========================================================

    bool matchesScalar(
        double actual,
        double expected,
        double tolerance = TEST_EPSILON
    )
    {
        return std::isfinite(actual) &&
               std::abs(actual - expected) <= tolerance;
    }

    bool matchesVector(
        const Vector3& actual,
        const Vector3& expected
    )
    {
        return
            matchesScalar(actual.x, expected.x) &&
            matchesScalar(actual.y, expected.y) &&
            matchesScalar(actual.z, expected.z);
    }

    bool matchesFace(
        const Mesh& mesh,
        std::size_t index,
        const std::array<VertexIndex, 3>& expected
    )
    {
        return
            index < mesh.faceCount() &&
            mesh.faces()[index].indices == expected;
    }

    bool rejectsStl(
        const fs::path& path,
        std::string_view expectedMessage = {}
    )
    {
        try
        {
            (void)readStl(path);
        }
        catch (const std::runtime_error& error)
        {
            if (expectedMessage.empty())
            {
                return true;
            }

            const std::string_view message(error.what());

            if (
                message.find(expectedMessage) !=
                std::string_view::npos
            )
            {
                return true;
            }

            std::cerr
                << "Unexpected import error: "
                << error.what() << '\n';

            return false;
        }

        return false;
    }

    std::string replaceOnce(
        std::string text,
        std::string_view original,
        std::string_view replacement
    )
    {
        const auto position = text.find(original);

        if (position == std::string::npos)
        {
            throw std::logic_error(
                "Test fixture replacement target not found."
            );
        }

        text.replace(
            position,
            original.size(),
            replacement
        );

        return text;
    }

    // =========================================================
    // REFERENCE GEOMETRIES
    // =========================================================

    Mesh makeTriangle()
    {
        Mesh mesh;

        mesh.addVertex({0, 0, 0});
        mesh.addVertex({1, 0, 0});
        mesh.addVertex({0, 1, 0});

        mesh.addFace(0, 1, 2);

        return mesh;
    }

    Mesh makeSquare()
    {
        Mesh mesh;

        mesh.addVertex({0, 0, 0});
        mesh.addVertex({10, 0, 0});
        mesh.addVertex({10, 10, 0});
        mesh.addVertex({0, 10, 0});

        mesh.addFace(0, 1, 2);
        mesh.addFace(0, 2, 3);

        return mesh;
    }

    Mesh makeMixedMesh()
    {
        Mesh mesh = makeTriangle();

        const auto collinear =
            mesh.addVertex({2, 0, 0});

        // Preserve a duplicate face and two types
        // of geometric degeneracy.
        mesh.addFace(0, 1, 2);
        mesh.addFace(0, 0, 1);
        mesh.addFace(0, 1, collinear);

        return mesh;
    }

    Mesh makeSignedZeroMesh()
    {
        Mesh mesh;

        mesh.addVertex({-0.0, 0, 0});
        mesh.addVertex({1, 0, 0});
        mesh.addVertex({1, 1, 0});

        mesh.addVertex({+0.0, 0, 0});
        mesh.addVertex({0, 1, 0});

        // The first and fourth stored vertices are
        // numerically equal despite different zero signs.
        mesh.addFace(0, 1, 2);
        mesh.addFace(3, 2, 4);

        return mesh;
    }

    Mesh makeNearbyVertexMesh()
    {
        Mesh mesh;

        // Use consecutive float values so the difference
        // survives both ASCII and binary STL encoding.
        const double nearby =
            static_cast<double>(
                std::nextafter(1.0f, 2.0f)
            );

        mesh.addVertex({1.0, 0, 0});
        mesh.addVertex({0, 1, 0});
        mesh.addVertex({0, 0, 1});
        mesh.addVertex({nearby, 0, 0});

        mesh.addFace(0, 1, 2);
        mesh.addFace(3, 1, 2);

        return mesh;
    }

    // =========================================================
    // ASCII FIXTURE GENERATION
    // =========================================================

    const std::string ASCII_TRIANGLE =
        "solid example\n"
        "facet normal 0 0 1\n"
        "outer loop\n"
        "vertex 0 0 0\n"
        "vertex 1 0 0\n"
        "vertex 0 1 0\n"
        "endloop\n"
        "endfacet\n"
        "endsolid example\n";

    std::string makeAsciiFixture(
        const Mesh& mesh
    )
    {
        std::ostringstream output;

        // Use a decimal point regardless of system locale.
        output.imbue(std::locale::classic());

        output << std::setprecision(
            std::numeric_limits<double>::max_digits10
        );

        output << "solid generated\n";

        for (const auto& face : mesh.faces())
        {
            // Declared normals are deliberately zero.
            // The importer must preserve vertex winding.
            output << "facet normal 0 0 0\n";
            output << "outer loop\n";

            for (const auto index : face.indices)
            {
                const auto& vertex =
                    mesh.vertices()[index];

                output
                    << "vertex "
                    << vertex.x << ' '
                    << vertex.y << ' '
                    << vertex.z << '\n';
            }

            output << "endloop\n";
            output << "endfacet\n";
        }

        output << "endsolid generated\n";

        return output.str();
    }

    // =========================================================
    // BINARY FIXTURE GENERATION
    // =========================================================

    void appendUint32LE(
        Bytes& bytes,
        std::uint32_t value
    )
    {
        for (unsigned int i = 0; i < 4; ++i)
        {
            bytes.push_back(
                static_cast<std::uint8_t>(
                    (value >> (8 * i)) & 0xffU
                )
            );
        }
    }

    void appendFloat32LE(
        Bytes& bytes,
        float value
    )
    {
        appendUint32LE(
            bytes,
            std::bit_cast<std::uint32_t>(value)
        );
    }

    void appendVector32LE(
        Bytes& bytes,
        const Vector3& vector
    )
    {
        appendFloat32LE(
            bytes,
            static_cast<float>(vector.x)
        );

        appendFloat32LE(
            bytes,
            static_cast<float>(vector.y)
        );

        appendFloat32LE(
            bytes,
            static_cast<float>(vector.z)
        );
    }

    Bytes makeBinaryFixture(
        const Mesh& mesh,
        std::string_view header = "Generated STL fixture",
        const Vector3& normal = {0, 0, 0}
    )
    {
        if (
            mesh.faceCount() >
            std::numeric_limits<std::uint32_t>::max()
        )
        {
            throw std::length_error(
                "Too many faces in binary test fixture."
            );
        }

        Bytes bytes(80, 0);

        for (
            std::size_t i = 0;
            i < header.size() && i < 80;
            ++i
        )
        {
            bytes[i] =
                static_cast<std::uint8_t>(header[i]);
        }

        appendUint32LE(
            bytes,
            static_cast<std::uint32_t>(
                mesh.faceCount()
            )
        );

        for (const auto& face : mesh.faces())
        {
            appendVector32LE(bytes, normal);

            for (const auto index : face.indices)
            {
                appendVector32LE(
                    bytes,
                    mesh.vertices()[index]
                );
            }

            // Default 16-bit attribute field: zero.
            bytes.push_back(0);
            bytes.push_back(0);
        }

        return bytes;
    }

    Bytes makeManualBinaryTriangle()
    {
        Bytes bytes(HEADER_SIZE, 0);

        // Triangle count = 1, explicitly little-endian.
        bytes[80] = 0x01;

        // Independent reference record:
        // normal = (0, 0, 1)
        // A = (-2.5, 0, 0)
        // B = (1, 0, 0)
        // C = (-2.5, 10.5, 0)
        // attribute = 0
        const std::array<std::uint8_t, RECORD_SIZE>
            record{
                // Normal.
                0x00, 0x00, 0x00, 0x00,
                0x00, 0x00, 0x00, 0x00,
                0x00, 0x00, 0x80, 0x3f,

                // Vertex A.
                0x00, 0x00, 0x20, 0xc0,
                0x00, 0x00, 0x00, 0x00,
                0x00, 0x00, 0x00, 0x00,

                // Vertex B.
                0x00, 0x00, 0x80, 0x3f,
                0x00, 0x00, 0x00, 0x00,
                0x00, 0x00, 0x00, 0x00,

                // Vertex C.
                0x00, 0x00, 0x20, 0xc0,
                0x00, 0x00, 0x28, 0x41,
                0x00, 0x00, 0x00, 0x00,

                // Attribute.
                0x00, 0x00
            };

        bytes.insert(
            bytes.end(),
            record.begin(),
            record.end()
        );

        return bytes;
    }

    void overwriteUint32LE(
        Bytes& bytes,
        std::size_t offset,
        std::uint32_t value
    )
    {
        for (unsigned int i = 0; i < 4; ++i)
        {
            bytes.at(offset + i) =
                static_cast<std::uint8_t>(
                    (value >> (8 * i)) & 0xffU
                );
        }
    }

    void writeMeshFixture(
        const fs::path& path,
        const Mesh& mesh,
        StlFormat format
    )
    {
        if (format == StlFormat::Ascii)
        {
            writeText(path, makeAsciiFixture(mesh));
        }
        else
        {
            writeBinary(path, makeBinaryFixture(mesh));
        }
    }

    // =========================================================
    // INTEGRATION VALIDATION
    // =========================================================

    bool validateTriangle(
        const StlImportResult& result,
        StlFormat expectedFormat
    )
    {
        const auto& mesh = result.mesh;

        if (
            result.format != expectedFormat ||
            result.nonZeroAttributeCount != 0 ||
            mesh.vertexCount() != 3 ||
            mesh.faceCount() != 1
        )
        {
            return false;
        }

        const auto normal = faceUnitNormal(mesh, 0);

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

    bool validateSquare(
        const StlImportResult& result,
        StlFormat expectedFormat
    )
    {
        const auto& mesh = result.mesh;

        if (
            result.format != expectedFormat ||
            mesh.vertexCount() != 4 ||
            mesh.faceCount() != 2
        )
        {
            return false;
        }

        const auto box = boundingBox(mesh);

        const auto topology = analyzeTopology(mesh);

        const auto graphics = buildRenderMesh(mesh);

        const auto n0 = faceUnitNormal(mesh, 0);
        const auto n1 = faceUnitNormal(mesh, 1);

        return
            matchesFace(mesh, 0, {0, 1, 2}) &&
            matchesFace(mesh, 1, {0, 2, 3}) &&
            matchesScalar(surfaceArea(mesh), 100.0) &&
            box.has_value() &&
            matchesVector(
                box->dimensions(),
                {10, 10, 0}
            ) &&
            n0.has_value() &&
            n1.has_value() &&
            matchesVector(*n0, {0, 0, 1}) &&
            matchesVector(*n1, {0, 0, 1}) &&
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
            graphics.attributes.size() == 36 &&
            graphics.skippedFaceCount == 0;
    }

    bool validateCube(
        const StlImportResult& result,
        StlFormat expectedFormat
    )
    {
        const auto& mesh = result.mesh;

        if (
            result.format != expectedFormat ||
            mesh.vertexCount() != 8 ||
            mesh.faceCount() != 12
        )
        {
            return false;
        }

        const auto box = boundingBox(mesh);

        const auto topology = analyzeTopology(mesh);

        const auto graphics = buildRenderMesh(mesh);

        bool outwardNormals = true;

        for (
            std::size_t i = 0;
            i < mesh.faceCount();
            ++i
        )
        {
            const auto normal =
                faceUnitNormal(mesh, i);

            const auto& point =
                mesh.vertices()[
                    mesh.faces()[i].indices[0]
                ];

            outwardNormals =
                outwardNormals &&
                normal.has_value() &&
                matchesScalar(
                    dot(*normal, point),
                    10.0
                ) &&
                matchesScalar(
                    faceArea(mesh, i),
                    200.0
                );
        }

        // The indexed vertex ordering may change during
        // import, but expanded graphical attributes must not.
        const auto referenceGraphics =
            buildRenderMesh(makeCube(20.0));

        return
            box.has_value() &&
            matchesVector(
                box->minimum,
                {-10, -10, -10}
            ) &&
            matchesVector(
                box->maximum,
                {10, 10, 10}
            ) &&
            matchesVector(box->center(), {0, 0, 0}) &&
            matchesVector(
                box->dimensions(),
                {20, 20, 20}
            ) &&
            matchesScalar(surfaceArea(mesh), 2400.0) &&
            countDegenerateFaces(mesh, 0.0) == 0 &&
            outwardNormals &&
            topology.edges.size() == 18 &&
            topology.boundaryEdgeCount == 0 &&
            topology.twoFaceEdgeCount == 18 &&
            topology.nonManifoldEdgeCount == 0 &&
            topology.inconsistentWindingEdgeCount == 0 &&
            topology.componentCount == 1 &&
            topology.analyzedFaceCount == 12 &&
            topology.skippedRepeatedIndexFaceCount == 0 &&
            graphics.vertexCount() == 36 &&
            graphics.attributes.size() == 216 &&
            graphics.skippedFaceCount == 0 &&
            graphics.attributes ==
                referenceGraphics.attributes;
    }

    struct InvalidAsciiCase
    {
        const char* name;
        std::string content;
        const char* expectedMessage;
    };

    struct InvalidBinaryCase
    {
        const char* name;
        Bytes content;
        const char* expectedMessage;
    };
}

/**
 * @brief Validates ASCII and binary STL import.
 *
 * Creates controlled temporary fixtures and validates
 * parsing, exact vertex indexing, mesh geometry,
 * topology, rendering data and malformed inputs.
 *
 * No Qt or OpenGL context is required.
 */
int main()
{
    int total = 0;
    int failures = 0;

    try
    {
        const TemporaryDirectory temporary;

        const auto run = [&](
            const std::string& name,
            auto operation
        )
        {
            ++total;

            bool passed = false;

            try
            {
                passed = operation();
            }
            catch (const std::exception& error)
            {
                std::cerr
                    << "Unexpected exception: "
                    << error.what() << '\n';
            }
            catch (...)
            {
                std::cerr
                    << "Unexpected unknown exception.\n";
            }

            failures += !passed;

            auto& output =
                passed ? std::cout : std::cerr;

            output
                << (passed ? "[PASS] " : "[FAIL] ")
                << name << '\n';
        };

        // =====================================================
        // VALID ASCII FILES
        // =====================================================

        run("ASCII triangle structure and geometry", [&]()
        {
            const auto path =
                temporary.path() / "triangle-ascii.stl";

            writeText(path, ASCII_TRIANGLE);

            return validateTriangle(
                readStl(path),
                StlFormat::Ascii
            );
        });

        run("ASCII CRLF, whitespace and no final newline", [&]()
        {
            const auto path =
                temporary.path() / "whitespace.stl";

            writeText(
                path,
                "\r\n"
                "\t solid example\r\n"
                "\t facet\t normal 0 0 1\r\n"
                "  outer\tloop\r\n"
                "\r\n"
                "vertex 0 0 0\r\n"
                "vertex 1 0 0\r\n"
                "vertex 0 1 0\r\n"
                "endloop \t\r\n"
                "endfacet\r\n"
                "endsolid example"
            );

            return validateTriangle(
                readStl(path),
                StlFormat::Ascii
            );
        });

        run("ASCII signed numbers and scientific notation", [&]()
        {
            const auto path =
                temporary.path() / "scientific.stl";

            writeText(
                path,
                "solid numeric\n"
                "facet normal 0 0 +1E0\n"
                "outer loop\n"
                "vertex -2.5e0 0 0\n"
                "vertex +1.0e0 0 0\n"
                "vertex -2.5 1.05E1 0\n"
                "endloop\n"
                "endfacet\n"
                "endsolid numeric\n"
            );

            const auto result = readStl(path);

            const auto& mesh = result.mesh;

            return
                result.format == StlFormat::Ascii &&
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

        run("ASCII declared normal does not change winding", [&]()
        {
            const auto path =
                temporary.path() / "wrong-normal-ascii.stl";

            writeText(
                path,
                replaceOnce(
                    ASCII_TRIANGLE,
                    "facet normal 0 0 1",
                    "facet normal 0 0 -2"
                )
            );

            return validateTriangle(
                readStl(path),
                StlFormat::Ascii
            );
        });

        run("ASCII solid names are optional", [&]()
        {
            const auto path =
                temporary.path() / "unnamed.stl";

            auto content = replaceOnce(
                ASCII_TRIANGLE,
                "solid example\n",
                "solid\n"
            );

            content = replaceOnce(
                content,
                "endsolid example\n",
                "endsolid\n"
            );

            writeText(path, content);

            return validateTriangle(
                readStl(path),
                StlFormat::Ascii
            );
        });

        run("ASCII solid names may differ", [&]()
        {
            const auto path =
                temporary.path() / "different-names.stl";

            writeText(
                path,
                replaceOnce(
                    ASCII_TRIANGLE,
                    "endsolid example",
                    "endsolid another object"
                )
            );

            return validateTriangle(
                readStl(path),
                StlFormat::Ascii
            );
        });

        run("ASCII coordinates retain double precision", [&]()
        {
            const auto path =
                temporary.path() / "double-precision.stl";

            writeText(
                path,
                replaceOnce(
                    ASCII_TRIANGLE,
                    "vertex 1 0 0",
                    "vertex 1.0000000000000002 0 0"
                )
            );

            const auto result = readStl(path);

            return
                result.mesh.vertexCount() == 3 &&
                result.mesh.vertices()[1].x ==
                    1.0000000000000002 &&
                result.mesh.vertices()[1].x != 1.0;
        });

        // =====================================================
        // VALID BINARY FILES
        // =====================================================

        run("Binary manually encoded IEEE 754 triangle", [&]()
        {
            const auto path =
                temporary.path() / "manual-binary.stl";

            const auto bytes =
                makeManualBinaryTriangle();

            writeBinary(path, bytes);

            const auto result = readStl(path);

            const auto& mesh = result.mesh;

            if (
                bytes.size() != 134 ||
                result.format != StlFormat::Binary ||
                result.nonZeroAttributeCount != 0 ||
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
                matchesFace(mesh, 0, {0, 1, 2}) &&
                matchesScalar(
                    surfaceArea(mesh),
                    18.375
                ) &&
                normal.has_value() &&
                matchesVector(*normal, {0, 0, 1});
        });

        run("Binary header beginning with solid", [&]()
        {
            const auto path =
                temporary.path() / "ambiguous-header.stl";

            writeBinary(
                path,
                makeBinaryFixture(
                    makeTriangle(),
                    "solid binary example"
                )
            );

            return validateTriangle(
                readStl(path),
                StlFormat::Binary
            );
        });

        run("Binary counts nonzero 16-bit attributes", [&]()
        {
            const auto path =
                temporary.path() / "attributes.stl";

            auto bytes =
                makeBinaryFixture(makeSquare());

            // First record: low attribute byte.
            bytes.at(HEADER_SIZE + 48) = 0x01;

            // Second record: high attribute byte.
            bytes.at(HEADER_SIZE + RECORD_SIZE + 49) =
                0x80;

            writeBinary(path, bytes);

            const auto result = readStl(path);

            return
                result.nonZeroAttributeCount == 2 &&
                validateSquare(
                    result,
                    StlFormat::Binary
                );
        });

        run("Binary declared normal does not change winding", [&]()
        {
            const auto path =
                temporary.path() / "wrong-normal-binary.stl";

            writeBinary(
                path,
                makeBinaryFixture(
                    makeTriangle(),
                    "Wrong normal",
                    {0, 0, -2}
                )
            );

            return validateTriangle(
                readStl(path),
                StlFormat::Binary
            );
        });

        // =====================================================
        // SHARED ASCII AND BINARY INTEGRATION TESTS
        // =====================================================

        for (
            const auto format :
            {StlFormat::Ascii, StlFormat::Binary}
        )
        {
            const std::string prefix =
                format == StlFormat::Ascii
                    ? "ASCII"
                    : "Binary";

            run(prefix + " first occurrence survives index growth", [&]()
            {
                Mesh source;
                source.addVertex({-0.0, 0, 0});
                source.addVertex({0, 1, 0});
                for (std::size_t i = 0; i < 4096; ++i)
                {
                    const auto id = source.addVertex(
                        {static_cast<double>(i + 1), 0, 0}
                    );
                    source.addFace(0, 1, id);
                }
                // Reuse a coordinate encountered before any table growth.
                const auto duplicate = source.addVertex({+0.0, 0, 0});
                source.addFace(4097, duplicate, 2);

                const auto path = temporary.path() / (prefix + "-growth.stl");
                writeMeshFixture(path, source, format);
                const auto result = readStl(path);
                const auto& mesh = result.mesh;
                if (mesh.vertexCount() != 4098 || mesh.faceCount() != 4097 ||
                    !matchesFace(mesh, 4096, {4097, 0, 2}))
                {
                    return false;
                }
                for (std::size_t i = 0; i < 4096; ++i)
                {
                    if (!matchesFace(mesh, i, {0, 1, i + 2}) ||
                        mesh.vertices()[i + 2].x != static_cast<double>(i + 1))
                    {
                        return false;
                    }
                }
                return true;
            });

            run(prefix + " repeated triangles share only coordinates", [&]()
            {
                auto source = makeTriangle();
                for (int i = 0; i < 512; ++i)
                {
                    source.addFace(0, 1, 2);
                }
                const auto path = temporary.path() / (prefix + "-repeat.stl");
                writeMeshFixture(path, source, format);
                const auto result = readStl(path);
                return result.mesh.vertexCount() == 3 &&
                       result.mesh.faceCount() == 513 &&
                       matchesFace(result.mesh, 512, {0, 1, 2});
            });

            run(
                prefix + " square geometry and topology",
                [&]()
                {
                    const auto path =
                        temporary.path() /
                        (prefix + "-square.stl");

                    writeMeshFixture(
                        path,
                        makeSquare(),
                        format
                    );

                    return validateSquare(
                        readStl(path),
                        format
                    );
                }
            );

            run(
                prefix + " cube geometry, topology and rendering",
                [&]()
                {
                    const auto path =
                        temporary.path() /
                        (prefix + "-cube.stl");

                    writeMeshFixture(
                        path,
                        makeCube(20.0),
                        format
                    );

                    return validateCube(
                        readStl(path),
                        format
                    );
                }
            );

            run(
                prefix + " preserves duplicate and degenerate faces",
                [&]()
                {
                    const auto path =
                        temporary.path() /
                        (prefix + "-mixed.stl");

                    writeMeshFixture(
                        path,
                        makeMixedMesh(),
                        format
                    );

                    const auto result = readStl(path);

                    const auto& mesh = result.mesh;

                    const auto graphics =
                        buildRenderMesh(mesh);

                    return
                        result.format == format &&
                        mesh.vertexCount() == 4 &&
                        mesh.faceCount() == 4 &&
                        matchesFace(mesh, 0, {0, 1, 2}) &&
                        matchesFace(mesh, 1, {0, 1, 2}) &&
                        matchesFace(mesh, 2, {0, 0, 1}) &&
                        matchesFace(mesh, 3, {0, 1, 3}) &&
                        countDegenerateFaces(
                            mesh, 0.0
                        ) == 2 &&
                        matchesScalar(
                            surfaceArea(mesh),
                            1.0
                        ) &&
                        graphics.skippedFaceCount == 2 &&
                        graphics.vertexCount() == 6;
                }
            );

            run(
                prefix + " signed zero coordinates share an index",
                [&]()
                {
                    const auto path =
                        temporary.path() /
                        (prefix + "-signed-zero.stl");

                    writeMeshFixture(
                        path,
                        makeSignedZeroMesh(),
                        format
                    );

                    const auto result = readStl(path);

                    const auto& mesh = result.mesh;

                    return
                        result.format == format &&
                        mesh.vertexCount() == 4 &&
                        mesh.faceCount() == 2 &&
                        matchesFace(mesh, 0, {0, 1, 2}) &&
                        matchesFace(mesh, 1, {0, 2, 3}) &&
                        mesh.vertices()[0].x == 0.0 &&
                        std::signbit(
                            mesh.vertices()[0].x
                        );
                }
            );

            run(
                prefix + " nearby distinct vertices are not welded",
                [&]()
                {
                    const auto path =
                        temporary.path() /
                        (prefix + "-nearby.stl");

                    writeMeshFixture(
                        path,
                        makeNearbyVertexMesh(),
                        format
                    );

                    const auto result = readStl(path);

                    const auto& mesh = result.mesh;

                    return
                        result.format == format &&
                        mesh.vertexCount() == 4 &&
                        mesh.faceCount() == 2 &&
                        matchesFace(mesh, 0, {0, 1, 2}) &&
                        matchesFace(mesh, 1, {3, 1, 2}) &&
                        mesh.vertices()[0].x == 1.0 &&
                        mesh.vertices()[3].x ==
                            static_cast<double>(
                                std::nextafter(1.0f, 2.0f)
                            );
                }
            );
        }

        // =====================================================
        // INVALID ASCII FILES
        // =====================================================

        const std::vector<InvalidAsciiCase> invalidAscii{
            {
                "Reject empty STL file",
                "",
                "Unsupported or malformed"
            },
            {
                "Reject invalid solid keyword",
                replaceOnce(
                    ASCII_TRIANGLE,
                    "solid example",
                    "solidModel example"
                ),
                "Unsupported or malformed"
            },
            {
                "Reject uppercase ASCII header",
                replaceOnce(
                    ASCII_TRIANGLE,
                    "solid example",
                    "SOLID example"
                ),
                "Unsupported or malformed"
            },
            {
                "Reject UTF-8 BOM in ASCII STL",
                "\xEF\xBB\xBF" + ASCII_TRIANGLE,
                "Unsupported or malformed"
            },
            {
                "Reject ASCII solid without triangles",
                "solid empty\nendsolid empty\n",
                "contains no triangles"
            },
            {
                "Reject missing normal keyword",
                replaceOnce(
                    ASCII_TRIANGLE,
                    "facet normal",
                    "facet wrong"
                ),
                "Expected facet normal"
            },
            {
                "Reject missing normal coordinate",
                replaceOnce(
                    ASCII_TRIANGLE,
                    "facet normal 0 0 1",
                    "facet normal 0 0"
                ),
                "Missing numeric value"
            },
            {
                "Reject missing outer loop",
                replaceOnce(
                    ASCII_TRIANGLE,
                    "outer loop\n",
                    ""
                ),
                "Expected outer loop"
            },
            {
                "Reject facet with two vertices",
                replaceOnce(
                    ASCII_TRIANGLE,
                    "vertex 1 0 0\n",
                    ""
                ),
                "Expected vertex"
            },
            {
                "Reject facet with four vertices",
                replaceOnce(
                    ASCII_TRIANGLE,
                    "endloop\n",
                    "vertex 1 1 0\nendloop\n"
                ),
                "Expected endloop"
            },
            {
                "Reject extra coordinate",
                replaceOnce(
                    ASCII_TRIANGLE,
                    "vertex 1 0 0",
                    "vertex 1 0 0 4"
                ),
                "Unexpected data after vector coordinates"
            },
            {
                "Reject numeric suffix",
                replaceOnce(
                    ASCII_TRIANGLE,
                    "vertex 1 0 0",
                    "vertex 1abc 0 0"
                ),
                "Invalid numeric value"
            },
            {
                "Reject malformed numeric sign",
                replaceOnce(
                    ASCII_TRIANGLE,
                    "vertex 1 0 0",
                    "vertex +-1 0 0"
                ),
                "Invalid numeric sign"
            },
            {
                "Reject decimal comma",
                replaceOnce(
                    ASCII_TRIANGLE,
                    "vertex 1 0 0",
                    "vertex 1,5 0 0"
                ),
                "Invalid numeric value"
            },
            {
                "Reject overflowing ASCII number",
                replaceOnce(
                    ASCII_TRIANGLE,
                    "vertex 1 0 0",
                    "vertex 1e9999 0 0"
                ),
                "outside the double range"
            },
            {
                "Reject underflowing ASCII number",
                replaceOnce(
                    ASCII_TRIANGLE,
                    "vertex 1 0 0",
                    "vertex 1e-9999 0 0"
                ),
                "outside the double range"
            },
            {
                "Reject NaN ASCII normal",
                replaceOnce(
                    ASCII_TRIANGLE,
                    "facet normal 0 0 1",
                    "facet normal nan 0 1"
                ),
                "Non-finite numeric value"
            },
            {
                "Reject infinite ASCII coordinate",
                replaceOnce(
                    ASCII_TRIANGLE,
                    "vertex 1 0 0",
                    "vertex inf 0 0"
                ),
                "Non-finite numeric value"
            },
            {
                "Reject missing endloop",
                replaceOnce(
                    ASCII_TRIANGLE,
                    "endloop\n",
                    ""
                ),
                "Expected endloop"
            },
            {
                "Reject missing endfacet",
                replaceOnce(
                    ASCII_TRIANGLE,
                    "endfacet\n",
                    ""
                ),
                "Expected endfacet"
            },
            {
                "Reject missing endsolid",
                replaceOnce(
                    ASCII_TRIANGLE,
                    "endsolid example\n",
                    ""
                ),
                "Unexpected end of file"
            },
            {
                "Reject trailing ASCII data",
                ASCII_TRIANGLE + "unexpected\n",
                "Unexpected data after endsolid"
            },
            {
                "Reject multiple ASCII solid blocks",
                ASCII_TRIANGLE + ASCII_TRIANGLE,
                "Unexpected data after endsolid"
            },
            {
                "Reject embedded null character",
                replaceOnce(
                    ASCII_TRIANGLE,
                    "example",
                    std::string("ex\0ample", 8)
                ),
                "Invalid ASCII character"
            },
            {
                "Reject non-ASCII solid name",
                replaceOnce(
                    ASCII_TRIANGLE,
                    "example",
                    "caf\xC3\xA9"
                ),
                "Invalid ASCII character"
            },
            {
                "Reject unexpected directive argument",
                replaceOnce(
                    ASCII_TRIANGLE,
                    "outer loop",
                    "outer loop extra"
                ),
                "Expected outer loop"
            }
        };

        for (
            std::size_t i = 0;
            i < invalidAscii.size();
            ++i
        )
        {
            const auto& test = invalidAscii[i];

            run(test.name, [&]()
            {
                const auto path =
                    temporary.path() /
                    (
                        "invalid-ascii-" +
                        std::to_string(i) +
                        ".stl"
                    );

                writeText(path, test.content);

                return rejectsStl(
                    path,
                    test.expectedMessage
                );
            });
        }

        // =====================================================
        // INVALID BINARY FILES
        // =====================================================

        run("Binary diagnostics preserve the failing record number", [&]()
        {
            auto bytes = makeBinaryFixture(makeSquare());
            overwriteUint32LE(bytes, HEADER_SIZE + RECORD_SIZE + 12, 0x7fc00000U);
            const auto path = temporary.path() / "bad-second-record.stl";
            writeBinary(path, bytes);
            return rejectsStl(
                path, "Binary STL triangle 2: Non-finite vertex coordinate."
            );
        });

        const Bytes validBinary =
            makeManualBinaryTriangle();

        Bytes truncatedRecord = validBinary;

        truncatedRecord.pop_back();

        Bytes incorrectCount = validBinary;

        overwriteUint32LE(incorrectCount, 80, 2);

        Bytes hugeCount = validBinary;

        overwriteUint32LE(
            hugeCount,
            80,
            0xffffffffU
        );

        Bytes trailingBytes = validBinary;

        trailingBytes.push_back(0x00);

        Bytes nanCoordinate = validBinary;

        // First vertex X: offset 84 + 12.
        overwriteUint32LE(
            nanCoordinate,
            HEADER_SIZE + 12,
            0x7fc00000U
        );

        Bytes infiniteNormal = validBinary;

        // Normal X: first four bytes of the record.
        overwriteUint32LE(
            infiniteNormal,
            HEADER_SIZE,
            0x7f800000U
        );

        Bytes bigEndianCount = validBinary;

        bigEndianCount[80] = 0x00;
        bigEndianCount[81] = 0x00;
        bigEndianCount[82] = 0x00;
        bigEndianCount[83] = 0x01;

        Bytes truncatedSolidHeader =
            makeBinaryFixture(
                makeTriangle(),
                "solid malformed binary"
            );

        truncatedSolidHeader.pop_back();

        const std::vector<InvalidBinaryCase> invalidBinary{
            {
                "Reject truncated binary header",
                Bytes(83, 0),
                "Unsupported or malformed"
            },
            {
                "Reject binary file without triangles",
                Bytes(84, 0),
                "contains no triangles"
            },
            {
                "Reject truncated binary triangle record",
                truncatedRecord,
                "Unsupported or malformed"
            },
            {
                "Reject incorrect binary triangle count",
                incorrectCount,
                "Unsupported or malformed"
            },
            {
                "Reject huge inconsistent binary triangle count",
                hugeCount,
                "Unsupported or malformed"
            },
            {
                "Reject unexpected trailing binary bytes",
                trailingBytes,
                "Unsupported or malformed"
            },
            {
                "Reject NaN binary vertex coordinate",
                nanCoordinate,
                "Non-finite vertex coordinate"
            },
            {
                "Reject infinite binary facet normal",
                infiniteNormal,
                "Non-finite facet normal"
            },
            {
                "Reject big-endian triangle count",
                bigEndianCount,
                "Unsupported or malformed"
            },
            {
                "Reject truncated binary with solid header",
                truncatedSolidHeader,
                "Invalid ASCII character"
            }
        };

        for (
            std::size_t i = 0;
            i < invalidBinary.size();
            ++i
        )
        {
            const auto& test = invalidBinary[i];

            run(test.name, [&]()
            {
                const auto path =
                    temporary.path() /
                    (
                        "invalid-binary-" +
                        std::to_string(i) +
                        ".stl"
                    );

                writeBinary(path, test.content);

                return rejectsStl(
                    path,
                    test.expectedMessage
                );
            });
        }

        // =====================================================
        // FILESYSTEM ACCESS
        // =====================================================

        run("Reject nonexistent STL file", [&]()
        {
            const auto path =
                temporary.path() / "does-not-exist.stl";

            return rejectsStl(
                path,
                "Unable to open STL file"
            );
        });

        run("Import STL from path containing spaces", [&]()
        {
            const auto path =
                temporary.path() /
                "reference triangle with spaces.stl";

            writeText(path, ASCII_TRIANGLE);

            return validateTriangle(
                readStl(path),
                StlFormat::Ascii
            );
        });
    }
    catch (const std::exception& error)
    {
        std::cerr
            << "STL test setup failed: "
            << error.what() << '\n';

        return EXIT_FAILURE;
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