#pragma once

#include <cstddef>
#include <limits>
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

        static constexpr std::size_t componentsPerTriangle =
            3 * componentsPerVertex;

        static constexpr std::size_t bytesPerTriangle =
            componentsPerTriangle * sizeof(float);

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
     * Positions are quantized to GPU single precision
     * before validating the resulting triangle geometry.
     * Normals are calculated from the quantized positions
     * to remain consistent with the rendered surface.
     *
     * Precision-induced degeneracy and orientation
     * reversal cause the entire conversion to fail.
     *
     * The input mesh is not modified.
     *
     * @throws std::range_error if float conversion causes
     *         triangle collapse or orientation reversal.
     * @throws std::overflow_error if geometric calculations
     *         fail or a coordinate exceeds the float range.
     * @param mesh Original indexed triangular mesh.
     * @param byteLimit Maximum attribute storage supported
     *        by the caller's rendering interface.
     * @param vertexLimit Maximum expanded vertex count
     *        supported by the caller's rendering interface.
     *
     * Storage capacity is validated before allocation.
     * If the source face count exceeds the available capacity,
     * renderable faces are counted independently to avoid
     * rejecting meshes solely because of degenerate faces.
     *
     * No arbitrary application-level memory budget or
     * geometric complexity limit is imposed.
     *
     * @throws std::length_error if renderable geometry exceeds
     *         container capacity or caller-specific API limits.
     * @throws std::bad_alloc if memory allocation fails.
     *
     * Time complexity: O(F).
     * Space complexity: O(F).
     */
    RenderMesh buildRenderMesh(
        const geometry::Mesh& mesh,
        std::size_t byteLimit =
            std::numeric_limits<std::size_t>::max(),
        std::size_t vertexLimit =
            std::numeric_limits<std::size_t>::max()
    );
}