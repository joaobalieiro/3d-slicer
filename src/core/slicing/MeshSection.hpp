#pragma once

#include <array>
#include <cstddef>
#include <optional>
#include <vector>

#include "SliceScene.hpp"

namespace slicer::slicing
{
    /// Within one solid and plane: {low, high} by Z, or {i, i} at vertex i.
    using SectionKey = std::array<geometry::VertexIndex, 2>;

    struct SectionPoint
    {
        double x, y; ///< World XY coordinates in mm.
        SectionKey key;

        bool isVertex() const noexcept
        {
            return key[0] == key[1];
        }
    };

    struct SectionSegment
    {
        SectionPoint from, to;
        std::size_t face; ///< Original triangle index.
    };

    enum class SectionIssue
    {
        DegenerateFace,
        PrecisionLoss,
        DuplicateSegment
    };

    struct SectionDiagnostic
    {
        SectionIssue issue;
        std::size_t face;
        std::optional<std::size_t> otherFace{};
    };

    struct MeshSection
    {
        SliceOrigin origin;
        double z;

        std::vector<SectionSegment> segments{};
        std::vector<SectionDiagnostic> diagnostics{};
    };

    /**
     * @brief Intersect one world-space solid with a horizontal plane in mm.
     *
     * Uses low.z <= z < high.z.
     * Outward winding keeps material on the left.
     *
     * Output is ordered by endpoint keys, not yet connected into contours.
     * Preserve the parent scene state. Diagnostics imply a partial section.
     *
     * @throws std::invalid_argument for missing faces or non-finite Z.
     *
     * Allocation errors propagate.
     *
     * For F faces and K candidate segments,
     * time is O(F + K log(K + 1)), space O(K) plus diagnostics.
     */
    [[nodiscard]] MeshSection sectionMesh(
        const SliceSolid& solid,
        double z
    );
}