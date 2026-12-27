#pragma once

#include "Contours.hpp"

namespace slicer::slicing
{
    enum class BoundaryRole
    {
        Exterior,
        Hole,
        Island
    };

    /**
     * @brief Classification of one directed contour.
     *
     * Entry i describes contours.loops[i],
     * preserving its original direction.
     */
    struct RegionBoundary
    {
        /// Positive for material, negative for holes, in mm^2.
        double signedArea;

        /// Index of the immediate enclosing contour.
        std::optional<std::size_t> parent{};

        /// Number of enclosing contours.
        std::size_t depth = 0;

        /**
         * @brief Determine the boundary role from nesting depth.
         */
        [[nodiscard]] BoundaryRole role() const noexcept
        {
            if (depth == 0)
            {
                return BoundaryRole::Exterior;
            }

            return depth % 2
                ? BoundaryRole::Hole
                : BoundaryRole::Island;
        }
    };

    enum class RegionIssue
    {
        UncertainArea,
        UncertainContainment,
        InconsistentWinding
    };

    /**
     * @brief Classification failure associated with
     *        one or two original contours.
     *
     * Loop indices refer to contours.loops.
     * An absent loop identifies a net area failure.
     */
    struct RegionDiagnostic
    {
        RegionIssue issue;

        std::optional<std::size_t> loop{};

        std::optional<std::size_t> other{};
    };

    /**
     * @brief Material classification for one solid
     *        and one horizontal section.
     *
     * The original section and contours remain
     * available for inspection after a failure.
     */
    struct RegionSet
    {
        ContourSet contours;

        std::vector<RegionBoundary> boundaries{};

        /// Net material area in mm^2.
        /// An empty valid section has zero area.
        std::optional<double> area{};

        std::optional<RegionDiagnostic> diagnostic{};
    };

    /**
     * @brief Build and classify one oriented section
     *        of one solid.
     *
     * @pre All segments belong to the same origin
     *      and horizontal plane in mm.
     *
     * Material must lie on the left when viewed
     * from the positive Z direction.
     *
     * @return On failure, no area or boundaries.
     *         Inspect contours first, then diagnostic
     *         for the first classification error.
     *
     * The parent scene state still applies.
     * Separate origins require a later Boolean union.
     *
     * @throws std::invalid_argument for non-finite
     *         XY coordinates or Z.
     *
     * Storage errors propagate.
     *
     * After buildContours(), for N segments and K loops:
     *
     * Time complexity: O(N * (K + 1)).
     * Additional space complexity: O(K).
     */
    [[nodiscard]] RegionSet classifyRegions(
        MeshSection section
    );
}