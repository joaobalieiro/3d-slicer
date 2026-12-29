#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <optional>
#include <span>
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

    namespace detail
    {
        // Slot 2*i names the start of segment i, 2*i+1 its end.
        struct KeyRef
        {
            SectionKey key;
            std::size_t slot;
        };

        // Compare the opposite endpoint as well when grouping segments.
        void orderKeys(std::vector<KeyRef>& refs,
                       std::span<const SectionSegment> segments = {});
    }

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

    /**
     * @brief Ordered horizontal cuts of one immutable world-space solid.
     *
     * A face starts at the first actual sample at or above its lowest Z.
     * It stays active only while the next sample is below its highest Z.
     * One link per face is reused for both the start and the active list.
     * No geometry is copied. Equal-Z faces have no active interval.
     *
     * @pre Supply bounds covering every referenced vertex. Keep the mesh
     *      immutable. A separate cursor is required for each traversal.
     * @throws std::invalid_argument on an invalid plan or missing geometry.
     *
     * Dense scheduling takes O(F + L) storage for F faces and L local
     * planes. Sparse scheduling caps the number of stored starts at F.
     * Across the stack each active face is visited once per intersected
     * sample. A single local plane or an index wider than 32 bits uses
     * the ordinary direct cut. Allocation errors propagate.
     */
    class SectionSweep final
    {
    public:
        /// Throws SliceCancelled at a scheduling checkpoint if requested.
        SectionSweep(SliceSolid solid, LayerPlan plan, StackControl work = {});

        /// Advance once, including empty layers. Discard on a failed cut.
        /// @throws std::out_of_range after the last layer.
        [[nodiscard]] MeshSection next();

        /// Number of faces passed to the intersection kernel on the last cut.
        [[nodiscard]] std::size_t lastVisits() const noexcept { return m_visits; }

    private:
        using Link = std::uint32_t;
        static constexpr Link end = (std::numeric_limits<Link>::max)();

        SliceSolid m_solid;
        LayerPlan m_plan;
        std::size_t m_index = 0, m_first, m_stop, m_visits = 0;
        std::vector<Link> m_links, m_heads;
        std::map<std::size_t, Link> m_sparse;
        Link m_active = end;
    };
}