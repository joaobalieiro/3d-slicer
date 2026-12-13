#pragma once

#include <filesystem>

#include "MeshLoader.hpp"
#include "geometry/MeshGeometry.hpp"
#include "math/Vector.hpp"

namespace slicer::io
{
    /**
     * @brief Stores an imported model and its geometric metadata.
     *
     * Owns the original indexed triangular mesh through
     * MeshLoadResult, preserving the imported coordinates,
     * connectivity and format-specific metadata.
     *
     * The bounding box and dimensions describe the original
     * mesh in local Cartesian coordinates.
     *
     * All geometric lengths are expressed in millimeters.
     *
     * Independent of Qt, OpenGL and GPU resources.
     *
     * The cached geometric properties must be recomputed
     * if the underlying mesh geometry is modified.
     */
    struct ImportedModel
    {
        /**
         * @brief Filesystem path used to import the model.
         *
         * Preserves the native filesystem representation,
         * including Unicode characters.
         */
        std::filesystem::path sourcePath;

        /**
         * @brief Original indexed mesh and import metadata.
         */
        MeshLoadResult imported{};

        /**
         * @brief Axis-aligned bounding box of the stored vertices.
         */
        geometry::AABB bounds{};

        /**
         * @brief Model dimensions along the X, Y and Z axes.
         *
         * Calculated from the difference between the
         * maximum and minimum bounding box coordinates.
         */
        math::Vector3 dimensions{};
    };

    /**
     * @brief Imports a model and calculates its geometric metadata.
     *
     * @param path Filesystem path to an STL or OBJ file.
     *
     * Delegates file parsing to the common mesh loading
     * interface and calculates the bounding box and dimensions
     * using the independent mathematical core.
     *
     * Transfers ownership of the imported mesh buffers
     * without copying the vertex and face containers.
     *
     * Does not translate, rotate, scale or repair the mesh.
     *
     * Successful loading does not guarantee topological
     * validity, printability or GPU representability.
     *
     * @return Imported model with geometric metadata.
     *
     * @throws std::runtime_error if import fails or the
     *         resulting mesh contains no vertices or faces.
     *
     * @throws std::overflow_error if the bounding box
     *         dimensions are not numerically representable.
     *
     * Filesystem, allocation and container exceptions
     * may also propagate to the caller.
     *
     * Additional time complexity: O(V).
     * Additional auxiliary space complexity: O(1),
     * excluding the imported mesh and source path.
     */
    ImportedModel loadImportedModel(
        const std::filesystem::path& path
    );
}