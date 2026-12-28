#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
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
     * @brief Indexed display copy of the imported model in local millimeters.
     *
     * Each used source position occurs once. Faces refer to positions by
     * 32-bit index. normals[i] and triangles[i] describe the same drawable
     * triangle. The original double-precision mesh remains authoritative.
     */
    struct IndexedRenderMesh
    {
        using Triple = std::array<float, 3>;
        using Face = std::array<std::uint32_t, 3>;
        static_assert(sizeof(Triple) == 12 && sizeof(Face) == 12);

        std::vector<Triple> positions;
        std::vector<Face> triangles;
        std::vector<Triple> normals;
        std::size_t skippedFaceCount = 0;

        /** Number of corners submitted for drawing (including reuse). */
        [[nodiscard]] std::size_t vertexCount() const noexcept
        {
            return triangles.size() * 3;
        }

        /** Logical byte size, excluding capacity and driver allocation. */
        [[nodiscard]] std::size_t byteCount() const noexcept
        {
            return positions.size() * sizeof(Triple) +
                   triangles.size() * sizeof(Face) + normals.size() * sizeof(Triple);
        }
    };

    /**
     * @brief Builds the indexed model using the same position and normal
     * validation as buildRenderMesh. Does not weld equal source vertices.
     * Input order and winding are retained after skipping zero normals.
     *
     * @throws std::length_error if 32-bit draw indices or storage run out.
     * @throws std::bad_alloc on storage failure.
     * @throws std::overflow_error on non-representable coordinates or geometry.
     * @throws std::range_error on collapse or winding changes after conversion.
     * Time and storage are O(V + F). Unused positions are never quantized.
     */
    [[nodiscard]] IndexedRenderMesh buildIndexedRenderMesh(const geometry::Mesh& mesh);

    /** Number of whole triangles fitting one draw and its normal buffer. */
    [[nodiscard]] constexpr std::size_t drawBatchSize(
        std::size_t remaining, std::size_t texels, std::size_t indexLimit) noexcept
    {
        const auto count = remaining < texels ? remaining : texels;
        return count < indexLimit / 3 ? count : indexLimit / 3;
    }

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