#pragma once

#include <cstddef>

#include "Mesh.hpp"

namespace slicer::geometry
{
    /**
     * @brief Circumradii in mm and number of sides
     *        per regular polygon.
     */
    struct FrustumProfile
    {
        double baseRadius;
        double topRadius;
        std::size_t segments;
    };

    /**
     * @brief Orientation of the two parallel polygonal sections.
     */
    enum class RingPlane
    {
        NormalToAxis,
        ParallelToBed
    };

    /**
     * @brief Builds a closed, outward-oriented cylinder
     *        or conical frustum.
     *
     * @param base First cap center in mm.
     * @param top Second cap center in mm.
     * @param profile Two positive radii and at least
     *        three segments.
     * @param plane Horizontal rings require top.z > base.z.
     *
     * @return Independent indexed mesh with
     *         2N + 2 vertices and 4N faces.
     *
     * @throws std::invalid_argument For invalid inputs
     *         or zero height.
     * @throws std::length_error If the mesh exceeds
     *         container capacity.
     * @throws std::bad_alloc If memory allocation fails.
     * @throws std::overflow_error For unrepresentable
     *         calculations.
     * @throws std::domain_error If rounding collapses
     *         or reverses a face.
     *
     * Time and output space are O(N).
     * Auxiliary space is O(1).
     */
    [[nodiscard]] Mesh makeFrustum(
        math::Vector3 base,
        math::Vector3 top,
        FrustumProfile profile,
        RingPlane plane
    );
}