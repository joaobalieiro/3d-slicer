#pragma once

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
}