#include "ObjReader.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

#include "math/Vector.hpp"

namespace slicer::io
{
    namespace
    {
        // Dimensionless tolerances applied only to
        // normalized polygon validation coordinates.
        constexpr double PLANARITY_TOLERANCE = 1e-10;
        constexpr double CONVEXITY_TOLERANCE = 1e-12;

        enum class ReferenceForm
        {
            Position,
            PositionTexture,
            PositionNormal,
            PositionTextureNormal
        };

        struct FaceReference
        {
            geometry::VertexIndex positionIndex;
            ReferenceForm form;
        };

        // =====================================================
        // ERROR REPORTING
        // =====================================================

        [[noreturn]] void fail(
            std::size_t lineNumber,
            std::string_view message
        )
        {
            throw std::runtime_error(
                "OBJ line " +
                std::to_string(lineNumber) +
                ": " +
                std::string(message)
            );
        }

        // =====================================================
        // TEXT AND TOKEN PROCESSING
        // =====================================================

        std::string_view takeToken(
            std::string_view& remaining
        )
        {
            constexpr std::string_view separators = " \t";

            const auto start =
                remaining.find_first_not_of(separators);

            if (start == std::string_view::npos)
            {
                remaining = {};
                return {};
            }

            remaining.remove_prefix(start);

            const auto end =
                remaining.find_first_of(separators);

            const auto token =
                remaining.substr(0, end);

            if (end == std::string_view::npos)
            {
                remaining = {};
            }
            else
            {
                remaining.remove_prefix(end);
            }

            return token;
        }

        std::string_view prepareLine(
            const std::string& line,
            std::size_t lineNumber
        )
        {
            std::string_view remaining(line);

            // Binary-mode file reading preserves CRLF.
            if (!remaining.empty() &&
                remaining.back() == '\r')
            {
                remaining.remove_suffix(1);
            }

            // Ignore full-line and inline comments.
            remaining = remaining.substr(
                0,
                remaining.find('#')
            );

            // The supported directive syntax uses
            // printable ASCII and horizontal tabs.
            for (const unsigned char character : remaining)
            {
                if (
                    (character < 32 &&
                     character != '\t') ||
                    character > 126
                )
                {
                    fail(
                        lineNumber,
                        "Invalid ASCII character."
                    );
                }
            }

            const auto last =
                remaining.find_last_not_of(" \t");

            if (
                last != std::string_view::npos &&
                remaining[last] == '\\'
            )
            {
                fail(
                    lineNumber,
                    "Line continuation is not supported."
                );
            }

            return remaining;
        }

        // =====================================================
        // NUMERIC PARSING
        // =====================================================

        double parseNumber(
            std::string_view token,
            std::size_t lineNumber
        )
        {
            if (token.empty())
            {
                fail(
                    lineNumber,
                    "Missing numeric value."
                );
            }

            // from_chars does not accept an explicit
            // leading positive sign.
            if (token.front() == '+')
            {
                token.remove_prefix(1);

                if (
                    token.empty() ||
                    token.front() == '+' ||
                    token.front() == '-'
                )
                {
                    fail(
                        lineNumber,
                        "Invalid numeric sign."
                    );
                }
            }

            double value = 0.0;

            const char* begin = token.data();

            const char* end =
                begin + token.size();

            const auto conversion =
                std::from_chars(
                    begin,
                    end,
                    value,
                    std::chars_format::general
                );

            if (
                conversion.ec ==
                std::errc::result_out_of_range
            )
            {
                fail(
                    lineNumber,
                    "Numeric value is outside the double range."
                );
            }

            if (
                conversion.ec != std::errc{} ||
                conversion.ptr != end
            )
            {
                fail(
                    lineNumber,
                    "Invalid numeric value."
                );
            }

            if (!std::isfinite(value))
            {
                fail(
                    lineNumber,
                    "Non-finite numeric value."
                );
            }

            return value;
        }

        std::int64_t parseIndex(
            std::string_view token,
            std::size_t lineNumber
        )
        {
            if (token.empty())
            {
                fail(
                    lineNumber,
                    "Missing face reference index."
                );
            }

            if (token.front() == '+')
            {
                token.remove_prefix(1);

                if (
                    token.empty() ||
                    token.front() == '+' ||
                    token.front() == '-'
                )
                {
                    fail(
                        lineNumber,
                        "Invalid index sign."
                    );
                }
            }

            std::int64_t value = 0;

            const char* begin = token.data();

            const char* end =
                begin + token.size();

            const auto conversion =
                std::from_chars(
                    begin,
                    end,
                    value,
                    10
                );

            if (
                conversion.ec ==
                std::errc::result_out_of_range
            )
            {
                fail(
                    lineNumber,
                    "Index is outside the signed 64-bit range."
                );
            }

            if (
                conversion.ec != std::errc{} ||
                conversion.ptr != end
            )
            {
                fail(
                    lineNumber,
                    "Invalid integer index."
                );
            }

            return value;
        }

        math::Vector3 parseVector(
            std::string_view& remaining,
            std::size_t lineNumber
        )
        {
            // Parse components sequentially to preserve
            // their original order in the source file.
            const double x = parseNumber(
                takeToken(remaining),
                lineNumber
            );

            const double y = parseNumber(
                takeToken(remaining),
                lineNumber
            );

            const double z = parseNumber(
                takeToken(remaining),
                lineNumber
            );

            return {x, y, z};
        }

        // =====================================================
        // GEOMETRIC VERTICES AND OPTIONAL ATTRIBUTES
        // =====================================================

        void parseVertex(
            std::string_view remaining,
            geometry::Mesh& mesh,
            std::size_t lineNumber
        )
        {
            const math::Vector3 position =
                parseVector(
                    remaining,
                    lineNumber
                );

            const auto weightToken =
                takeToken(remaining);

            if (!weightToken.empty())
            {
                const double weight =
                    parseNumber(
                        weightToken,
                        lineNumber
                    );

                // The supported subset contains Cartesian
                // positions, not rational control points.
                if (weight != 1.0)
                {
                    fail(
                        lineNumber,
                        "Only vertex weight w = 1 is supported."
                    );
                }
            }

            if (!takeToken(remaining).empty())
            {
                fail(
                    lineNumber,
                    "Unexpected data after vertex coordinates."
                );
            }

            // Preserve every declared position, including
            // coincident and currently unreferenced vertices.
            mesh.addVertex(position);
        }

        void parseTextureCoordinate(
            std::string_view remaining,
            std::size_t lineNumber
        )
        {
            std::size_t componentCount = 0;

            while (true)
            {
                const auto token =
                    takeToken(remaining);

                if (token.empty())
                {
                    break;
                }

                if (componentCount == 3)
                {
                    fail(
                        lineNumber,
                        "Too many texture coordinate components."
                    );
                }

                (void)parseNumber(
                    token,
                    lineNumber
                );

                ++componentCount;
            }

            if (componentCount == 0)
            {
                fail(
                    lineNumber,
                    "Texture coordinate requires at least one component."
                );
            }
        }

        void parseNormal(
            std::string_view remaining,
            std::size_t lineNumber
        )
        {
            // Validate the declared normal without
            // storing or normalizing its components.
            (void)parseVector(
                remaining,
                lineNumber
            );

            if (!takeToken(remaining).empty())
            {
                fail(
                    lineNumber,
                    "Unexpected data after normal coordinates."
                );
            }
        }

        // =====================================================
        // INDEX RESOLUTION
        // =====================================================

        std::size_t resolveIndex(
            std::string_view token,
            std::size_t elementCount,
            std::size_t lineNumber,
            std::string_view elementType
        )
        {
            const std::int64_t index =
                parseIndex(
                    token,
                    lineNumber
                );

            if (index == 0)
            {
                fail(
                    lineNumber,
                    "OBJ indices cannot be zero."
                );
            }

            // Avoid negating INT64_MIN directly.
            const std::uint64_t magnitude =
                index > 0
                    ? static_cast<std::uint64_t>(index)
                    : static_cast<std::uint64_t>(
                        -(index + 1)
                      ) + 1;

            if (magnitude > elementCount)
            {
                fail(
                    lineNumber,
                    std::string(elementType) +
                    " index is out of range."
                );
            }

            // Conversion is safe after checking the
            // magnitude against the container index range.
            const auto offset =
                static_cast<std::size_t>(magnitude);

            if (index > 0)
            {
                return offset - 1;
            }

            return elementCount - offset;
        }

        // =====================================================
        // FACE REFERENCE PARSING
        // =====================================================

        FaceReference parseFaceReference(
            std::string_view token,
            std::size_t vertexCount,
            std::size_t textureCount,
            std::size_t normalCount,
            std::size_t lineNumber
        )
        {
            const auto firstSlash =
                token.find('/');

            const auto positionToken =
                token.substr(0, firstSlash);

            const geometry::VertexIndex positionIndex =
                resolveIndex(
                    positionToken,
                    vertexCount,
                    lineNumber,
                    "Position"
                );

            // Form: v
            if (firstSlash == std::string_view::npos)
            {
                return {
                    positionIndex,
                    ReferenceForm::Position
                };
            }

            const auto suffix =
                token.substr(firstSlash + 1);

            const auto secondSlash =
                suffix.find('/');

            // Form: v/vt
            if (secondSlash == std::string_view::npos)
            {
                (void)resolveIndex(
                    suffix,
                    textureCount,
                    lineNumber,
                    "Texture"
                );

                return {
                    positionIndex,
                    ReferenceForm::PositionTexture
                };
            }

            const auto textureToken =
                suffix.substr(0, secondSlash);

            const auto normalToken =
                suffix.substr(secondSlash + 1);

            if (
                normalToken.find('/') !=
                std::string_view::npos
            )
            {
                fail(
                    lineNumber,
                    "Too many fields in face reference."
                );
            }

            // A second slash requires a normal index.
            (void)resolveIndex(
                normalToken,
                normalCount,
                lineNumber,
                "Normal"
            );

            // Form: v//vn
            if (textureToken.empty())
            {
                return {
                    positionIndex,
                    ReferenceForm::PositionNormal
                };
            }

            // Form: v/vt/vn
            (void)resolveIndex(
                textureToken,
                textureCount,
                lineNumber,
                "Texture"
            );

            return {
                positionIndex,
                ReferenceForm::PositionTextureNormal
            };
        }

        // =====================================================
        // POLYGON VALIDATION
        // =====================================================

        bool isFinite(
            const math::Vector3& vector
        )
        {
            return
                std::isfinite(vector.x) &&
                std::isfinite(vector.y) &&
                std::isfinite(vector.z);
        }

        /**
         * @brief Temporary buffers owned by one import operation.
         *
         * Capacity tracks the largest face read so far. Each new face
         * starts with empty buffers and retains independent validation.
         */
        struct FaceScratch
        {
            std::vector<geometry::VertexIndex> indices;
            std::vector<math::Vector3> normalized;
        };

        void validateConvexPolygon(
            const geometry::Mesh& mesh,
            FaceScratch& scratch,
            std::size_t lineNumber
        )
        {
            const auto& indices = scratch.indices;
            const auto& vertices =
                mesh.vertices();

            const auto& origin =
                vertices[indices[0]];

            auto& normalized = scratch.normalized;
            normalized.clear();
            normalized.reserve(indices.size());

            double polygonScale = 0.0;

            // Translate the polygon to a local origin
            // and determine its characteristic scale.
            for (const auto index : indices)
            {
                const auto& point = vertices[index];

                const math::Vector3 displacement{
                    point.x - origin.x,
                    point.y - origin.y,
                    point.z - origin.z
                };

                if (!isFinite(displacement))
                {
                    fail(
                        lineNumber,
                        "Polygon displacement exceeds the numeric range."
                    );
                }

                polygonScale = std::max({
                    polygonScale,
                    std::abs(displacement.x),
                    std::abs(displacement.y),
                    std::abs(displacement.z)
                });

                normalized.push_back(displacement);
            }

            if (polygonScale == 0.0)
            {
                fail(
                    lineNumber,
                    "Polygon has zero geometric extent."
                );
            }

            // Divide directly instead of multiplying by
            // the reciprocal, which could overflow for
            // extremely small polygon scales.
            for (auto& point : normalized)
            {
                point.x /= polygonScale;
                point.y /= polygonScale;
                point.z /= polygonScale;
            }

            // The first normalized point is the origin.
            // The first three vertices determine the
            // reference plane and orientation.
            const math::Vector3 rawNormal =
                math::cross(
                    normalized[1],
                    normalized[2]
                );

            const double normalMagnitude =
                math::norm(rawNormal);

            if (
                !std::isfinite(normalMagnitude) ||
                normalMagnitude <= CONVEXITY_TOLERANCE
            )
            {
                fail(
                    lineNumber,
                    "Polygon has a degenerate reference plane."
                );
            }

            const auto normal =
                math::normalize(rawNormal);

            if (!normal)
            {
                fail(
                    lineNumber,
                    "Unable to compute polygon reference normal."
                );
            }

            // Test coplanarity without projecting or
            // modifying the original geometric vertices.
            for (const auto& point : normalized)
            {
                const double distance =
                    std::abs(
                        math::dot(*normal, point)
                    );

                if (
                    !std::isfinite(distance) ||
                    distance > PLANARITY_TOLERANCE
                )
                {
                    fail(
                        lineNumber,
                        "Non-planar polygon is not supported."
                    );
                }
            }

            // Every directed polygon edge must support
            // the same strictly convex projected region.
            // This rejects concavity, repeated vertices,
            // collinear boundary vertices and crossings.
            for (
                std::size_t i = 0;
                i < normalized.size();
                ++i
            )
            {
                const std::size_t next =
                    (i + 1) % normalized.size();

                const math::Vector3 edge =
                    math::subtract(
                        normalized[next],
                        normalized[i]
                    );

                for (
                    std::size_t j = 0;
                    j < normalized.size();
                    ++j
                )
                {
                    if (j == i || j == next)
                    {
                        continue;
                    }

                    const math::Vector3 relative =
                        math::subtract(
                            normalized[j],
                            normalized[i]
                        );

                    const double orientation =
                        math::dot(
                            *normal,
                            math::cross(edge, relative)
                        );

                    if (
                        !std::isfinite(orientation) ||
                        orientation <= CONVEXITY_TOLERANCE
                    )
                    {
                        fail(
                            lineNumber,
                            "Polygon is not strictly convex and simple."
                        );
                    }
                }
            }
        }

        // =====================================================
        // TRIANGULATION
        // =====================================================

        void triangulateFace(
            geometry::Mesh& mesh,
            FaceScratch& scratch,
            std::size_t lineNumber
        )
        {
            const auto& indices = scratch.indices;
            if (indices.size() < 3)
            {
                fail(
                    lineNumber,
                    "Face requires at least three vertices."
                );
            }

            // Preserve original triangles without
            // applying polygon-specific validity rules.
            if (indices.size() == 3)
            {
                mesh.addFace(
                    indices[0],
                    indices[1],
                    indices[2]
                );

                return;
            }

            // Complete polygon validation before
            // inserting any generated triangles.
            validateConvexPolygon(
                mesh,
                scratch,
                lineNumber
            );

            // Triangle fan: preserve the original
            // boundary order and reuse existing indices.
            for (
                std::size_t i = 1;
                i < indices.size() - 1;
                ++i
            )
            {
                mesh.addFace(
                    indices[0],
                    indices[i],
                    indices[i + 1]
                );
            }
        }

        // =====================================================
        // FACE DECLARATION PROCESSING
        // =====================================================

        void parseFace(
            std::string_view remaining,
            ObjImportResult& result,
            FaceScratch& scratch,
            std::size_t textureCount,
            std::size_t normalCount,
            std::size_t lineNumber
        )
        {
            auto& indices = scratch.indices;
            indices.clear();

            ReferenceForm expectedForm =
                ReferenceForm::Position;

            while (true)
            {
                const auto token =
                    takeToken(remaining);

                if (token.empty())
                {
                    break;
                }

                const FaceReference reference =
                    parseFaceReference(
                        token,
                        result.mesh.vertexCount(),
                        textureCount,
                        normalCount,
                        lineNumber
                    );

                if (indices.empty())
                {
                    expectedForm = reference.form;
                }
                else if (reference.form != expectedForm)
                {
                    fail(
                        lineNumber,
                        "Mixed face reference forms are not supported."
                    );
                }

                indices.push_back(
                    reference.positionIndex
                );
            }

            triangulateFace(
                result.mesh,
                scratch,
                lineNumber
            );

            // Update metadata only after the entire
            // source face has been successfully processed.
            ++result.sourceFaceCount;

            if (indices.size() > 3)
            {
                ++result.triangulatedPolygonCount;
            }
        }
    }

    // =========================================================
    // PUBLIC IMPORT INTERFACE
    // =========================================================

    ObjImportResult readObj(
        const std::filesystem::path& path
    )
    {
        std::ifstream file(
            path,
            std::ios::binary
        );

        if (!file)
        {
            throw std::runtime_error(
                "Unable to open OBJ file."
            );
        }

        ObjImportResult result;
        FaceScratch scratch;

        std::size_t textureCount = 0;
        std::size_t normalCount = 0;
        std::size_t lineNumber = 0;

        std::string line;

        while (std::getline(file, line))
        {
            ++lineNumber;

            auto remaining =
                prepareLine(
                    line,
                    lineNumber
                );

            const auto directive =
                takeToken(remaining);

            if (directive.empty())
            {
                continue;
            }

            if (directive == "v")
            {
                parseVertex(
                    remaining,
                    result.mesh,
                    lineNumber
                );
            }
            else if (directive == "vt")
            {
                parseTextureCoordinate(
                    remaining,
                    lineNumber
                );

                ++textureCount;
            }
            else if (directive == "vn")
            {
                parseNormal(
                    remaining,
                    lineNumber
                );

                ++normalCount;
            }
            else if (directive == "f")
            {
                parseFace(
                    remaining,
                    result,
                    scratch,
                    textureCount,
                    normalCount,
                    lineNumber
                );
            }
            else if (
                directive == "o" ||
                directive == "g" ||
                directive == "s" ||
                directive == "mtllib" ||
                directive == "usemtl"
            )
            {
                // Object and material metadata do not
                // affect geometric vertex indexing.
                // External material files are not opened.
                continue;
            }
            else
            {
                fail(
                    lineNumber,
                    "Unsupported OBJ directive: " +
                    std::string(directive) + "."
                );
            }
        }

        if (file.bad() || !file.eof())
        {
            throw std::runtime_error(
                "OBJ file reading failed."
            );
        }

        if (result.mesh.faceCount() == 0)
        {
            throw std::runtime_error(
                "OBJ file contains no faces."
            );
        }

        return result;
    }
}