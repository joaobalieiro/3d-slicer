#pragma once

#include <cstddef>
#include <span>
#include <vector>

namespace slicer::slicing
{
    /// World XY coordinates in mm, independent of mesh indices.
    struct Point2
    {
        double x, y;

        bool operator==(const Point2&) const = default;
    };

    struct Segment2
    {
        Point2 from, to;
    };

    enum class SegmentRelation
    {
        Disjoint,
        EndpointTouch,   ///< One endpoint common to both segments.
        InteriorTouch,   ///< One endpoint inside the other segment.
        Crossing,        ///< Single point interior to both segments.
        Overlap          ///< Collinear intersection of positive length.
    };

    /**
     * @brief Classify two closed segments using their stored coordinates.
     *
     * No snapping, welding or intersection point rounding.
     * Invariant under swapping or reversing segments.
     *
     * @pre IEEE binary64, default rounding, gradual underflow, no fast math.
     * @throws std::invalid_argument for non-finite or zero-length input.
     *
     * O(1) time and space for binary64.
     */
    [[nodiscard]] SegmentRelation classifySegments(
        const Segment2& a,
        const Segment2& b
    );

    struct SegmentPair
    {
        std::size_t first, second;
    };

    struct SegmentCut
    {
        std::size_t edge, other;  ///< Input indices.
        Point2 point;             ///< Rounded world XY in mm.
        SegmentRelation relation;
        std::size_t rank = 0;     ///< Exact local order, starting at zero.
        std::size_t contact = 0;  ///< Shared by the two records of one contact.
    };

    /**
     * @brief Exact orientation sign for stored XY coordinates in mm.
     * @return +1 on the left, -1 on the right, 0 on the line.
     * @throws std::invalid_argument for invalid input.
     * Same floating-point requirements as classifySegments(). O(1).
     */
    [[nodiscard]] int orient2D(const Segment2& s, Point2 p);

    /**
     * @brief Test whether a proper crossing lies strictly above y in mm.
     * @pre Same arithmetic requirements as classifySegments().
     * @throws std::invalid_argument for a non-crossing or non-finite input.
     * O(1) time and space for binary64.
     */
    [[nodiscard]] bool crossingAbove(
        const Segment2& a, const Segment2& b, double y
    );

    /**
     * @brief Construct and order contacts for candidate pairs of edges.
     *
     * Uses classifySegments() preconditions. Each contact appears on both
     * edges. An overlap contributes both ends. Repeated pairs are ignored.
     * Sorted by edge, directed position and other edge. Equal ranks on
     * one edge denote the same exact point. XY alone is not an identity.
     * Endpoints are included only when they participate in a contact.
     *
     * @throws std::out_of_range for an invalid index.
     * @throws std::invalid_argument for a self-pair or invalid paired edge.
     * Allocation errors propagate. For P pairs and K emitted records
     * before deduplication, O(P + K log(K + 1)) time and O(K) storage.
     */
    [[nodiscard]] std::vector<SegmentCut> buildSegmentCuts(
        std::span<const Segment2> edges,
        std::span<const SegmentPair> pairs
    );
}