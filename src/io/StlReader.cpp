#include "StlReader.hpp"

#include <array>
#include <bit>
#include <charconv>
#include <climits>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <functional>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <unordered_map>

namespace slicer::io
{
    namespace
    {
        constexpr std::size_t BINARY_HEADER_SIZE = 84;
        constexpr std::size_t BINARY_TRIANGLE_SIZE = 50;

        constexpr std::size_t TRIANGLE_COUNT_OFFSET = 80;
        constexpr std::size_t ATTRIBUTE_OFFSET = 48;

        static_assert(CHAR_BIT == 8);
        static_assert(sizeof(float) == 4);
        static_assert(std::numeric_limits<float>::is_iec559);
        static_assert(std::numeric_limits<float>::digits == 24);

        using TrianglePositions =
            std::array<math::Vector3, 3>;

        // =====================================================
        // COMMON VALIDATION
        // =====================================================

        bool isFinite(const math::Vector3& vector)
        {
            return std::isfinite(vector.x) &&
                   std::isfinite(vector.y) &&
                   std::isfinite(vector.z);
        }

        // =====================================================
        // EXACT VERTEX INDEXING
        // =====================================================

        struct VertexKey
        {
            double x;
            double y;
            double z;

            bool operator==(const VertexKey&) const = default;
        };

        double canonicalCoordinate(double value) noexcept
        {
            // Make both signed zero representations
            // produce the same vertex key.
            return value == 0.0 ? 0.0 : value;
        }

        struct VertexKeyHash
        {
            std::size_t operator()(
                const VertexKey& key
            ) const
            {
                const std::size_t hx =
                    std::hash<double>{}(key.x);

                const std::size_t hy =
                    std::hash<double>{}(key.y);

                const std::size_t hz =
                    std::hash<double>{}(key.z);

                std::size_t seed = hx;

                // Combine coordinate hashes using unsigned
                // arithmetic, as in mesh edge hashing.
                seed ^= hy +
                    static_cast<std::size_t>(0x9e3779b9U) +
                    (seed << 6) +
                    (seed >> 2);

                seed ^= hz +
                    static_cast<std::size_t>(0x9e3779b9U) +
                    (seed << 6) +
                    (seed >> 2);

                return seed;
            }
        };

        class VertexIndexer
        {
        public:
            explicit VertexIndexer(geometry::Mesh& mesh)
                : m_mesh(mesh)
            {
            }

            void addTriangle(
                const TrianglePositions& positions
            )
            {
                std::array<geometry::VertexIndex, 3>
                    indices{};

                // Index vertices sequentially to preserve
                // deterministic first-occurrence ordering.
                for (
                    std::size_t i = 0;
                    i < positions.size();
                    ++i
                )
                {
                    indices[i] = getOrAdd(positions[i]);
                }

                m_mesh.addFace(
                    indices[0],
                    indices[1],
                    indices[2]
                );
            }

        private:
            geometry::VertexIndex getOrAdd(
                const math::Vector3& position
            )
            {
                if (!isFinite(position))
                {
                    throw std::runtime_error(
                        "STL vertex coordinates must be finite."
                    );
                }

                const VertexKey key{
                    canonicalCoordinate(position.x),
                    canonicalCoordinate(position.y),
                    canonicalCoordinate(position.z)
                };

                const auto existing = m_indices.find(key);

                if (existing != m_indices.end())
                {
                    return existing->second;
                }

                const geometry::VertexIndex index =
                    m_mesh.addVertex(position);

                m_indices.emplace(key, index);

                return index;
            }

            geometry::Mesh& m_mesh;

            std::unordered_map<
                VertexKey,
                geometry::VertexIndex,
                VertexKeyHash
            > m_indices;
        };

        // =====================================================
        // STREAM AND BINARY DECODING
        // =====================================================

        void rewindStream(std::istream& stream)
        {
            // Clear EOF and fail flags before seeking.
            stream.clear();

            stream.seekg(0, std::ios::beg);

            if (!stream)
            {
                throw std::runtime_error(
                    "Unable to rewind STL input stream."
                );
            }
        }

        template<std::size_t N>
        void readExact(
            std::istream& stream,
            std::array<std::uint8_t, N>& bytes,
            std::string_view context
        )
        {
            stream.read(
                reinterpret_cast<char*>(bytes.data()),
                static_cast<std::streamsize>(N)
            );

            if (!stream)
            {
                throw std::runtime_error(
                    "Incomplete data or read error while reading " +
                    std::string(context) + "."
                );
            }
        }

        std::uint16_t readUint16LE(
            const std::uint8_t* bytes
        )
        {
            return static_cast<std::uint16_t>(
                static_cast<std::uint16_t>(bytes[0]) |
                (static_cast<std::uint16_t>(bytes[1]) << 8)
            );
        }

        std::uint32_t readUint32LE(
            const std::uint8_t* bytes
        )
        {
            return
                static_cast<std::uint32_t>(bytes[0]) |
                (static_cast<std::uint32_t>(bytes[1]) << 8) |
                (static_cast<std::uint32_t>(bytes[2]) << 16) |
                (static_cast<std::uint32_t>(bytes[3]) << 24);
        }

        float readFloat32LE(
            const std::uint8_t* bytes
        )
        {
            const std::uint32_t bits =
                readUint32LE(bytes);

            return std::bit_cast<float>(bits);
        }

        math::Vector3 readVector32LE(
            const std::uint8_t* bytes,
            const std::string& context,
            std::string_view field
        )
        {
            const math::Vector3 result{
                static_cast<double>(
                    readFloat32LE(bytes)
                ),
                static_cast<double>(
                    readFloat32LE(bytes + 4)
                ),
                static_cast<double>(
                    readFloat32LE(bytes + 8)
                )
            };

            if (!isFinite(result))
            {
                throw std::runtime_error(
                    context + ": Non-finite " +
                    std::string(field) + "."
                );
            }

            return result;
        }

        std::uint64_t expectedBinarySize(
            std::uint32_t triangleCount
        )
        {
            // Widen before multiplying to avoid overflow
            // in the 32-bit triangle count domain.
            return
                static_cast<std::uint64_t>(
                    BINARY_HEADER_SIZE
                ) +
                static_cast<std::uint64_t>(
                    BINARY_TRIANGLE_SIZE
                ) * triangleCount;
        }

        // =====================================================
        // FORMAT DETECTION
        // =====================================================

        bool isAsciiWhitespace(int character) noexcept
        {
            return character == ' '  ||
                   character == '\t' ||
                   character == '\r' ||
                   character == '\n';
        }

        bool hasAsciiPrefix(std::istream& stream)
        {
            int character = stream.get();

            // Permit leading whitespace before the solid
            // directive, but require an exact keyword.
            while (isAsciiWhitespace(character))
            {
                character = stream.get();
            }

            constexpr std::string_view keyword = "solid";

            for (const char expected : keyword)
            {
                if (character != expected)
                {
                    return false;
                }

                character = stream.get();
            }

            // A prefix such as "solidModel" is not a
            // valid solid directive.
            return
                character == std::char_traits<char>::eof() ||
                isAsciiWhitespace(character);
        }

        StlFormat detectFormat(
            std::istream& stream,
            std::uint64_t fileSize
        )
        {
            rewindStream(stream);

            if (fileSize >= BINARY_HEADER_SIZE)
            {
                std::array<
                    std::uint8_t,
                    BINARY_HEADER_SIZE
                > header{};

                readExact(
                    stream,
                    header,
                    "STL header"
                );

                const std::uint32_t triangleCount =
                    readUint32LE(
                        header.data() + TRIANGLE_COUNT_OFFSET
                    );

                if (
                    expectedBinarySize(triangleCount) ==
                    fileSize
                )
                {
                    // Binary headers may begin with "solid".
                    // Structural size matching has priority.
                    rewindStream(stream);

                    return StlFormat::Binary;
                }
            }

            rewindStream(stream);

            const bool asciiCandidate =
                hasAsciiPrefix(stream);

            if (stream.bad() ||
                (stream.fail() && !stream.eof()))
            {
                throw std::runtime_error(
                    "STL format detection failed during reading."
                );
            }

            rewindStream(stream);

            if (asciiCandidate)
            {
                return StlFormat::Ascii;
            }

            throw std::runtime_error(
                "Unsupported or malformed STL representation."
            );
        }

        // =====================================================
        // ASCII LINE AND TOKEN PROCESSING
        // =====================================================

        std::runtime_error asciiError(
            std::size_t lineNumber,
            std::string_view message
        )
        {
            return std::runtime_error(
                "ASCII STL line " +
                std::to_string(lineNumber) +
                ": " +
                std::string(message)
            );
        }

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

        class AsciiLines
        {
        public:
            explicit AsciiLines(std::istream& stream)
                : m_stream(stream)
            {
            }

            bool next()
            {
                while (std::getline(m_stream, m_line))
                {
                    ++m_lineNumber;

                    // Files are opened in binary mode,
                    // so remove the CR from CRLF endings.
                    if (!m_line.empty() &&
                        m_line.back() == '\r')
                    {
                        m_line.pop_back();
                    }

                    // Accept printable ASCII and horizontal
                    // tabs, but reject embedded binary data.
                    for (const unsigned char character : m_line)
                    {
                        if (
                            (character < 32 &&
                             character != '\t') ||
                            character > 126
                        )
                        {
                            throw asciiError(
                                m_lineNumber,
                                "Invalid ASCII character."
                            );
                        }
                    }

                    if (
                        m_line.find_first_not_of(" \t") !=
                        std::string::npos
                    )
                    {
                        return true;
                    }
                }

                if (m_stream.bad() || !m_stream.eof())
                {
                    throw asciiError(
                        m_lineNumber + 1,
                        "File reading failed."
                    );
                }

                return false;
            }

            void requireNext(std::string_view expected)
            {
                if (!next())
                {
                    throw asciiError(
                        m_lineNumber + 1,
                        "Unexpected end of file while expecting " +
                        std::string(expected) + "."
                    );
                }
            }

            std::string_view text() const noexcept
            {
                return m_line;
            }

            std::size_t lineNumber() const noexcept
            {
                return m_lineNumber;
            }

        private:
            std::istream& m_stream;

            std::string m_line;

            std::size_t m_lineNumber = 0;
        };

        double parseNumber(
            std::string_view token,
            std::size_t lineNumber
        )
        {
            if (token.empty())
            {
                throw asciiError(
                    lineNumber,
                    "Missing numeric value."
                );
            }

            // Floating-point from_chars does not accept
            // a leading positive sign.
            if (token.front() == '+')
            {
                token.remove_prefix(1);

                if (
                    token.empty() ||
                    token.front() == '+' ||
                    token.front() == '-'
                )
                {
                    throw asciiError(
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
                throw asciiError(
                    lineNumber,
                    "Numeric value is outside the double range."
                );
            }

            if (
                conversion.ec != std::errc{} ||
                conversion.ptr != end
            )
            {
                throw asciiError(
                    lineNumber,
                    "Invalid numeric value."
                );
            }

            if (!std::isfinite(value))
            {
                throw asciiError(
                    lineNumber,
                    "Non-finite numeric value."
                );
            }

            return value;
        }

        void expectDirective(
            AsciiLines& lines,
            std::string_view first,
            std::string_view second = {}
        )
        {
            std::string expected(first);

            if (!second.empty())
            {
                expected += ' ';
                expected += second;
            }

            lines.requireNext(expected);

            auto remaining = lines.text();

            if (
                takeToken(remaining) != first ||
                (!second.empty() &&
                 takeToken(remaining) != second) ||
                !takeToken(remaining).empty()
            )
            {
                throw asciiError(
                    lines.lineNumber(),
                    "Expected " + expected + "."
                );
            }
        }

        math::Vector3 parseVectorLine(
            const AsciiLines& lines,
            std::string_view first,
            std::string_view second = {}
        )
        {
            auto remaining = lines.text();

            if (
                takeToken(remaining) != first ||
                (!second.empty() &&
                 takeToken(remaining) != second)
            )
            {
                std::string expected(first);

                if (!second.empty())
                {
                    expected += ' ';
                    expected += second;
                }

                throw asciiError(
                    lines.lineNumber(),
                    "Expected " + expected + "."
                );
            }

            const double x = parseNumber(
                takeToken(remaining),
                lines.lineNumber()
            );

            const double y = parseNumber(
                takeToken(remaining),
                lines.lineNumber()
            );

            const double z = parseNumber(
                takeToken(remaining),
                lines.lineNumber()
            );

            if (!takeToken(remaining).empty())
            {
                throw asciiError(
                    lines.lineNumber(),
                    "Unexpected data after vector coordinates."
                );
            }

            return {x, y, z};
        }

        // =====================================================
        // ASCII STL READER
        // =====================================================

        StlImportResult readAsciiStl(
            std::istream& stream
        )
        {
            StlImportResult result;

            result.format = StlFormat::Ascii;

            VertexIndexer indexer(result.mesh);

            AsciiLines lines(stream);

            lines.requireNext("solid");

            auto header = lines.text();

            if (takeToken(header) != "solid")
            {
                throw asciiError(
                    lines.lineNumber(),
                    "Expected solid directive."
                );
            }

            // The optional solid name is not used
            // as a geometric identifier.
            while (true)
            {
                lines.requireNext(
                    "facet normal or endsolid"
                );

                auto current = lines.text();

                const auto keyword =
                    takeToken(current);

                if (keyword == "endsolid")
                {
                    // Only whitespace may follow the
                    // single supported solid block.
                    if (lines.next())
                    {
                        throw asciiError(
                            lines.lineNumber(),
                            "Unexpected data after endsolid."
                        );
                    }

                    break;
                }

                // Validate the declared normal, but use
                // face winding as the geometric reference.
                (void)parseVectorLine(
                    lines,
                    "facet",
                    "normal"
                );

                expectDirective(
                    lines,
                    "outer",
                    "loop"
                );

                TrianglePositions positions{};

                for (auto& position : positions)
                {
                    lines.requireNext("vertex");

                    position = parseVectorLine(
                        lines,
                        "vertex"
                    );
                }

                expectDirective(lines, "endloop");
                expectDirective(lines, "endfacet");

                // Insert only after the complete facet
                // structure has been validated.
                indexer.addTriangle(positions);
            }

            return result;
        }

        // =====================================================
        // BINARY STL READER
        // =====================================================

        StlImportResult readBinaryStl(
            std::istream& stream,
            std::uint64_t fileSize
        )
        {
            std::array<
                std::uint8_t,
                BINARY_HEADER_SIZE
            > header{};

            readExact(
                stream,
                header,
                "binary STL header"
            );

            const std::uint32_t triangleCount =
                readUint32LE(
                    header.data() + TRIANGLE_COUNT_OFFSET
                );

            if (
                expectedBinarySize(triangleCount) !=
                fileSize
            )
            {
                throw std::runtime_error(
                    "Binary STL triangle count does not match file size."
                );
            }

            StlImportResult result;

            result.format = StlFormat::Binary;

            VertexIndexer indexer(result.mesh);

            std::array<
                std::uint8_t,
                BINARY_TRIANGLE_SIZE
            > record{};

            for (
                std::uint32_t i = 0;
                i < triangleCount;
                ++i
            )
            {
                // Human-readable triangle numbers are
                // one-based in import error messages.
                const std::string context =
                    "Binary STL triangle " +
                    std::to_string(
                        static_cast<std::uint64_t>(i) + 1
                    );

                readExact(
                    stream,
                    record,
                    context
                );

                // Validate the normal without storing it.
                (void)readVector32LE(
                    record.data(),
                    context,
                    "facet normal"
                );

                TrianglePositions positions{};

                for (
                    std::size_t corner = 0;
                    corner < positions.size();
                    ++corner
                )
                {
                    // Skip the 12-byte normal. Each
                    // vertex occupies another 12 bytes.
                    const std::size_t offset =
                        12 + corner * 12;

                    positions[corner] = readVector32LE(
                        record.data() + offset,
                        context,
                        "vertex coordinate"
                    );
                }

                const std::uint16_t attribute =
                    readUint16LE(
                        record.data() + ATTRIBUTE_OFFSET
                    );

                if (attribute != 0)
                {
                    ++result.nonZeroAttributeCount;
                }

                indexer.addTriangle(positions);
            }

            // Detect unexpected trailing data, including
            // files that changed during the read operation.
            if (
                stream.peek() !=
                std::char_traits<char>::eof()
            )
            {
                throw std::runtime_error(
                    "Unexpected data after binary STL triangles."
                );
            }

            if (stream.bad() || !stream.eof())
            {
                throw std::runtime_error(
                    "Binary STL final read failed."
                );
            }

            return result;
        }
    }

    // =========================================================
    // PUBLIC IMPORT INTERFACE
    // =========================================================

    StlImportResult readStl(
        const std::filesystem::path& path
    )
    {
        std::ifstream file(
            path,
            std::ios::binary | std::ios::ate
        );

        if (!file)
        {
            throw std::runtime_error(
                "Unable to open STL file."
            );
        }

        const std::streamoff endPosition =
            static_cast<std::streamoff>(file.tellg());

        if (endPosition < 0)
        {
            throw std::runtime_error(
                "Unable to determine STL file size."
            );
        }

        const std::uint64_t fileSize =
            static_cast<std::uint64_t>(endPosition);

        const StlFormat format =
            detectFormat(file, fileSize);

        StlImportResult result =
            format == StlFormat::Binary
                ? readBinaryStl(file, fileSize)
                : readAsciiStl(file);

        if (result.mesh.faceCount() == 0)
        {
            throw std::runtime_error(
                "STL file contains no triangles."
            );
        }

        return result;
    }
}