#pragma once

#include <cstddef>
#include <filesystem>

#include "geometry/Mesh.hpp"

namespace slicer::io
{
    /**
     * @brief Contains the result of a successful OBJ import.
     *
     * Coordinates are interpreted in millimeters.
     * Original vertex ordering and connectivity are preserved.
     * Polygonal faces are converted to triangles.
     */
    struct ObjImportResult
    {
        geometry::Mesh mesh;

        /**
         * @brief Number of original face declarations.
         */
        std::size_t sourceFaceCount = 0;

        /**
         * @brief Number of faces containing more than
         *        three vertices that were triangulated.
         */
        std::size_t triangulatedPolygonCount = 0;
    };

    /**
     * @brief Reads a polygonal Wavefront OBJ file.
     *
     * @param path Filesystem path to the source OBJ file.
     *
     * @return Indexed triangular mesh and import metadata.
     *
     * Supports positive and negative position, texture
     * and normal indices referencing previously declared
     * elements.
     *
     * Texture coordinates and declared normals are
     * validated but not stored.
     *
     * Distinct position indices remain distinct even
     * when their coordinates are numerically equal.
     *
     * Unreferenced vertices, duplicate triangles and
     * degenerate triangles are preserved.
     *
     * Faces with more than three vertices must satisfy
     * numerical coplanarity and strict convexity criteria.
     * Supported polygons are triangulated using a fan.
     *
     * Original vertex coordinates are never modified
     * during polygon validation or triangulation.
     *
     * Object names, groups, smoothing groups and material
     * directives are ignored.
     *
     * @throws std::runtime_error if the file cannot be
     *         opened or contains malformed or unsupported
     *         data.
     *
     * Memory allocation and container capacity exceptions
     * may also propagate to the caller.
     *
     * Successful import does not establish geometric
     * validity, topological validity or printability.
     *
     * Time complexity: O(B + sum(n_i^2)), where the sum
     * includes polygonal faces with more than three vertices.
     *
     * Space complexity: O(V + T + K + L).
     *
     * B: file size in bytes.
     * V: number of declared geometric vertices.
     * T: number of generated triangles.
     * K: maximum number of vertices in a source face.
     * L: maximum input line length.
     */
    ObjImportResult readObj(
        const std::filesystem::path& path
    );
}