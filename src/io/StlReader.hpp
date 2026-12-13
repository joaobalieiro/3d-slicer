#pragma once

#include <cstddef>
#include <filesystem>

#include "geometry/Mesh.hpp"

namespace slicer::io
{
    /**
     * @brief Identifies the representation of an STL file.
     */
    enum class StlFormat
    {
        Ascii,
        Binary
    };

    /**
     * @brief Contains the result of a successful STL import.
     *
     * Mesh coordinates are interpreted in millimeters.
     * Face order and winding are preserved.
     */
    struct StlImportResult
    {
        geometry::Mesh mesh;

        StlFormat format = StlFormat::Ascii;

        // Number of binary triangle records containing
        // a nonzero attribute field.
        std::size_t nonZeroAttributeCount = 0;
    };

    /**
     * @brief Reads an ASCII or binary STL file.
     *
     * @param path Filesystem path to the source STL file.
     *
     * @return Indexed triangular mesh and import metadata.
     *
     * Format detection prioritizes the standard binary
     * file-size relationship before checking the ASCII header.
     *
     * Vertices with exactly equal numeric coordinates share
     * the same index. Positive and negative zero compare equal.
     * No geometric tolerance or approximate welding is applied.
     *
     * Declared facet normals are validated but not stored.
     * Degenerate faces and duplicate triangles are preserved.
     * Nonzero binary attribute fields are counted but ignored.
     *
     * @throws std::runtime_error if the file cannot be opened,
     *         the representation is unsupported, or the
     *         file contains invalid or incomplete data.
     *
     * Memory allocation and container capacity exceptions
     * may also propagate to the caller.
     *
     * A successful import does not guarantee geometric
     * validity, topological validity or printability.
     *
     * Average time complexity: O(B + F).
     * Worst-case time complexity: O(B + F^2).
     * Space complexity: O(V + F + L).
     *
     * B: file size in bytes.
     * F: number of triangular faces.
     * V: number of unique vertices.
     * L: maximum ASCII line length.
     */
    StlImportResult readStl(
        const std::filesystem::path& path
    );
}