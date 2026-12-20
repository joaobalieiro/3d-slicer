#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <optional>

// Screen-space interaction math is independent of widgets and OpenGL.
// Point must provide x(), y(), subtraction, scalar multiplication and
// a static dotProduct. All positions use logical pixels.
namespace slicer::interaction
{
    // Reject unstable inverse perspective calculations
    // near the vanishing point of a projected axis.
    inline constexpr double MIN_PROJECTION_RATIO = 0.05;

    // Angular coordinates become unreliable close to
    // the projected rotation center.
    inline constexpr double MIN_ROTATION_RADIUS = 3.0;

    /**
     * @brief Immutable projection parameters captured
     *        at the beginning of an axial translation.
     *
     * The drag remains independent of subsequent graphical
     * updates and changes to the selected object's position.
     *
     * No mesh data or persistent object references are stored.
     */
    template<class Point>
    struct AxisDrag
    {
        // World axis index: X = 0, Y = 1, Z = 2.
        std::size_t axis = 0;

        // Normalized projected direction in logical pixels.
        Point direction;

        // Original positive camera-space pivot depth.
        double depth = 0.0;

        // Camera-space Z component of the world axis.
        double axisDepth = 0.0;

        // Perspective-adjusted displacement coefficient.
        double gain = 0.0;

        /**
         * @brief Converts cursor displacement into a signed
         *        world-space translation in millimeters.
         *
         * @param delta Cursor displacement from mouse press.
         *
         * @return Signed translation along the selected axis,
         *         or std::nullopt for unstable projections.
         *
         * The original projection is retained throughout
         * the drag to avoid cumulative numerical drift.
         *
         * Time complexity: O(1).
         * Auxiliary space complexity: O(1).
         */
        [[nodiscard]]
        std::optional<double> displacementMm(
            const Point& delta
        ) const noexcept
        {
            const double projected =
                Point::dotProduct(
                    delta,
                    direction
                );

            const double denominator =
                gain + projected * axisDepth;

            // Prevent crossing the projected vanishing
            // point or approaching a singular solution.
            if (
                !std::isfinite(projected) ||
                !std::isfinite(denominator) ||
                gain <= 0.0 ||
                denominator <=
                    gain * MIN_PROJECTION_RATIO
            )
            {
                return std::nullopt;
            }

            const double displacement =
                depth * projected / denominator;

            if (!std::isfinite(displacement))
            {
                return std::nullopt;
            }

            return displacement;
        }
    };

    /**
     * @brief Projection parameters for a constrained
     *        world-axis rotation.
     *
     * Captures the inverse projected basis at mouse press.
     * Subsequent angular measurements remain independent
     * of changes to the selected object's orientation.
     *
     * Angular quantities are expressed in radians.
     */
    template<class Point>
    struct RotationDrag
    {
        // World rotation axis: X = 0, Y = 1, Z = 2.
        std::size_t axis = 0;

        // Projected transformation pivot.
        Point origin;

        // Rows of the inverse projected rotation basis.
        Point cosineRow;
        Point sineRow;

        // Initial angular coordinate of the cursor.
        double initialAngle = 0.0;

        // Continuous angular displacement from mouse press.
        double accumulatedAngle = 0.0;

        // Previous cursor sample in logical viewport coordinates.
        Point lastPosition;

        /**
         * @brief Detects cursor trajectories passing through
         *        the unstable center of a rotation ring.
         *
         * @param next Candidate cursor position.
         *
         * @return True when the cursor trajectory intersects
         *         the protected region around the pivot.
         *
         * Evaluates the complete segment between consecutive
         * cursor samples. This also detects fast movements
         * that would otherwise skip the central region.
         *
         * Rejecting these trajectories prevents abrupt
         * angular changes close to half a revolution.
         *
         * Time complexity: O(1).
         * Auxiliary space complexity: O(1).
         */
        [[nodiscard]]
        bool crossesPivot(
            const Point& next
        ) const noexcept
        {
            const Point step =
                next - lastPosition;

            const Point offset =
                origin - lastPosition;

            const double length2 =
                Point::dotProduct(
                    step,
                    step
                );

            if (!std::isfinite(length2))
            {
                return true;
            }

            // Project the pivot onto the cursor segment.
            // Clamp the parameter to the sampled interval.
            const double t = length2 > 0.0
                ? std::clamp(
                    Point::dotProduct(
                        offset,
                        step
                    ) / length2,
                    0.0,
                    1.0
                )
                : 0.0;

            const Point nearest =
                offset - step * t;

            const double distance2 =
                Point::dotProduct(
                    nearest,
                    nearest
                );

            return
                !std::isfinite(distance2) ||
                distance2 <=
                    MIN_ROTATION_RADIUS *
                    MIN_ROTATION_RADIUS;
        }

        /**
         * @brief Reconstructs the angular coordinate of
         *        a cursor position in the rotation plane.
         *
         * @param position Cursor position in logical pixels.
         *
         * @return Signed angle in radians or std::nullopt
         *         for invalid or unstable coordinates.
         *
         * The common perspective scale cancels during
         * angular reconstruction.
         *
         * Time complexity: O(1).
         * Auxiliary space complexity: O(1).
         */
        [[nodiscard]]
        std::optional<double> angleAt(
            const Point& position
        ) const noexcept
        {
            const Point relative =
                position - origin;

            const double radius =
                std::hypot(
                    relative.x(),
                    relative.y()
                );

            if (
                !std::isfinite(radius) ||
                radius < MIN_ROTATION_RADIUS
            )
            {
                return std::nullopt;
            }

            const double x =
                Point::dotProduct(
                    relative,
                    cosineRow
                );

            const double y =
                Point::dotProduct(
                    relative,
                    sineRow
                );

            if (
                !std::isfinite(x) ||
                !std::isfinite(y) ||
                (x == 0.0 && y == 0.0)
            )
            {
                return std::nullopt;
            }

            return std::atan2(y, x);
        }

        /**
         * @brief Computes continuous angular displacement.
         *
         * @param position Current cursor position.
         *
         * @return Continuous signed displacement in radians.
         *
         * Selects the equivalent angular branch closest to
         * the previously accepted displacement, preventing
         * discontinuities across the atan2 branch cut.
         *
         * Consecutive cursor samples must represent less
         * than half a revolution.
         */
        [[nodiscard]]
        std::optional<double> displacementRadians(
            const Point& position
        ) const noexcept
        {
            const auto angle = angleAt(position);

            if (!angle)
            {
                return std::nullopt;
            }

            constexpr double fullTurn =
                2.0 * std::numbers::pi;

            const double raw =
                *angle - initialAngle;

            const double revolutions = std::round(
                (accumulatedAngle - raw) / fullTurn
            );

            const double continuous =
                raw + revolutions * fullTurn;

            if (!std::isfinite(continuous))
            {
                return std::nullopt;
            }

            return continuous;
        }
    };
}
