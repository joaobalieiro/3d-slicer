#pragma once

#include "MeshSection.hpp"

namespace slicer::slicing
{
    /// Ordered indices into ContourSet::section.segments,
    /// without repetition.
    using Contour = std::vector<std::size_t>;

    enum class ContourIssue
    {
        InvalidSegment,
        KeyMismatch,
        OpenEnd,
        Branch,
        WrongDirection,
        Crossing,
        ContactOrAmbiguity
    };

    /**
     * @brief Diagnostic referring to the original
     *        section segments and their source faces.
     */
    struct ContourDiagnostic
    {
        ContourIssue issue;

        std::size_t segment;

        std::optional<std::size_t> other{};

        std::optional<SectionKey> node{};
    };

    /**
     * @brief Original section, reconstructed directed
     *        cycles and geometric diagnostics.
     */
    struct ContourSet
    {
        MeshSection section;

        std::vector<Contour> loops{};

        std::vector<ContourDiagnostic> diagnostics{};

        /**
         * @brief Verify local section and contour diagnostics.
         *
         * The parent SliceScene state still applies.
         */
        [[nodiscard]] bool clean() const noexcept
        {
            return section.diagnostics.empty() &&
                   diagnostics.empty();
        }
    };

    /**
     * @brief Recover directed cycles for one solid
     *        and one horizontal plane in mm.
     *
     * The returned set owns the input.
     * No positional welding or gap repair is performed.
     *
     * Unaffected loops remain available for inspection
     * after a diagnostic.
     *
     * @throws std::invalid_argument for a non-finite
     *         plane or non-finite XY coordinates.
     *
     * Allocation errors propagate.
     *
     * For N segments, P projected pairs on the selected axis, C
     * conflicting pairs and D diagnostics, time is O(N log(N+1) + P)
     * plus O(C log(C+1)) when restoring X order after a Y sweep.
     * Space complexity is O(N + D). Dense crossings can be quadratic.
     */
    [[nodiscard]] ContourSet buildContours(
        MeshSection section
    );
}