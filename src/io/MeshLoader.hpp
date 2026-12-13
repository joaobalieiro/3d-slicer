#pragma once

#include <cstddef>
#include <filesystem>

#include "geometry/Mesh.hpp"

namespace slicer::io
{
    /**
     * @brief Identifies the actual format of an imported mesh.
     */
    enum class MeshFormat
    {
        StlAscii,
        StlBinary,
        Obj,
        Unknown
    };

    /**
     * @brief Contains a successfully imported mesh and
     *        standardized import metadata.
     *
     * Coordinates are interpreted in millimeters.
     * Format-specific geometry and connectivity policies
     * are determined by the corresponding reader.
     */
    struct MeshLoadResult
    {
        /**
         * @brief Imported indexed triangular mesh.
         */
        geometry::Mesh mesh;

        /**
         * @brief Actual format identified during import.
         *
         * Unknown represents a result that has not yet
         * been populated by a successful mesh import.
         */
        MeshFormat format = MeshFormat::Unknown;

        /**
         * @brief Number of faces in the source file,
         *        before polygon triangulation.
         */
        std::size_t sourceFaceCount = 0;

        /**
         * @brief Number of source polygons containing
         *        more than three vertices that were
         *        converted into triangles.
         *
         * Zero for STL imports.
         */
        std::size_t triangulatedPolygonCount = 0;

        /**
         * @brief Number of binary STL triangle records
         *        containing a nonzero attribute field.
         *
         * Zero for ASCII STL and OBJ imports.
         */
        std::size_t nonZeroAttributeCount = 0;
    };

    /**
     * @brief Imports a mesh using the reader corresponding
     *        to the source file extension.
     *
     * @param path Filesystem path to the source mesh file.
     *
     * @return Imported triangular mesh and standardized
     *         metadata.
     *
     * Supports .stl and .obj extensions using
     * case-insensitive ASCII matching.
     *
     * STL representation detection is delegated
     * to the STL reader.
     *
     * Reader-specific validation, indexing and
     * triangulation policies are preserved.
     *
     * No fallback reader, geometric repair or
     * automatic unit conversion is applied.
     *
     * @throws std::runtime_error if the file extension
     *         is unsupported or the selected reader
     *         rejects the file.
     *
     * Filesystem, allocation and container capacity
     * exceptions may also propagate to the caller.
     *
     * Successful import does not guarantee that
     * the mesh is geometrically valid, topologically
     * valid or printable.
     *
     * Import complexity depends on the selected reader.
     * Result conversion does not copy mesh buffers.
     */
    MeshLoadResult loadMesh(
        const std::filesystem::path& path
    );
}