#pragma once

#include <cstddef>
#include <span>
#include <optional>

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
        ParallelToBed,
        Mitered
    };

    /**
     * @brief Center and circumradius of one polygonal section in mm.
     */
    struct ProfileRing
    {
        math::Vector3 center;
        double radius;
    };

    /**
     * @brief Joins K rings and caps only the first and last.
     *
     * @param rings At least two finite centers with
     *        positive radii in mm.
     * @param n Number of sides per ring, at least three.
     * @param plane Bed-parallel rings require strictly increasing Z.
     *        NormalToAxis accepts exactly two distinct centers.
     *        Mitered cuts a constant-radius shaft at angle
     *        bisectors. Only straight sections may taper.
     *        Does not detect nonadjacent self-intersections.
     * @param apex Optional point beyond the terminal ring for a conical end.
     *
     * @return Closed indexed mesh with K*N + 2 vertices
     *         and 2*K*N faces.
     *
     * @throws std::invalid_argument For incompatible
     *         sections or inputs.
     * @throws std::length_error If storage capacity
     *         would be exceeded.
     * @throws std::bad_alloc If allocation fails.
     * @throws std::overflow_error For unrepresentable calculations.
     * @throws std::domain_error For collapsed or reversed faces.
     *
     * Time and output space are O(K*N).
     * Auxiliary space is O(1).
     */
    [[nodiscard]] Mesh makeRingMesh(
        std::span<const ProfileRing> rings,
        std::size_t n,
        RingPlane plane,
        std::optional<math::Vector3> apex = std::nullopt
    );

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