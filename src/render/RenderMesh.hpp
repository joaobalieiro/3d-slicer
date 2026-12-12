#pragma once

#include <cstddef>
#include <vector>

#include "geometry/Mesh.hpp"

namespace slicer::render
{
    /**
     * @brief Stores expanded triangle attributes for flat shading.
     *
     * Each vertex record contains six interleaved float values:
     * position X, Y, Z followed by normal X, Y, Z.
     *
     * Positions are expressed in local coordinates (mm).
     * Normals are dimensionless.
     */
    struct RenderMesh
    {
        static constexpr std::size_t componentsPerVertex = 6;

        std::vector<float> attributes;

        std::size_t skippedFaceCount = 0;

        /**
         * @brief Returns the number of expanded vertex records.
         */
        std::size_t vertexCount() const noexcept;
    };

    /**
     * @brief Converts an indexed mesh to flat-shaded vertex records.
     *
     * Preserves the original triangle order and winding.
     * Each triangle contributes three independent vertex records.
     *
     * Faces with a zero computed normal are skipped.
     * No implicit geometric tolerance is applied.
     *
     * The input mesh is not modified.
     *
     * @throws std::overflow_error if geometric calculations
     *         fail or a coordinate exceeds the float range.
     * @throws std::length_error if the attribute count exceeds
     *         the container capacity.
     *
     * Time complexity: O(F).
     * Space complexity: O(F).
     */
    RenderMesh buildRenderMesh(
        const geometry::Mesh& mesh
    );
}