#pragma once

#include "BooleanRegions.hpp"

#include <cstdint>
#include <variant>

namespace slicer::slicing
{
    /// Areas in mm^2. Each group is already a union.
    struct LayerAreas
    {
        double parts, supports, overlap, total;
    };

    struct LayerSource
    {
        SliceOrigin origin;
        std::size_t face;
    };

    /// Local contacts between the two unions without shared interior.
    struct LayerContact
    {
        enum class Kind { Point, Edge };

        Kind kind;
        std::size_t halfEdge; ///< Point at origin(h), or edge h/2 with part on left.
    };

    struct LayerGeometry
    {
        BooleanOverlay overlay;
        BooleanResult parts, supports, overlap, total;
        std::vector<LayerContact> contacts;
        std::vector<std::size_t> ends; ///< Exclusive source ends, parts first.
    };

    /// Retains the snapshot, its revision and all capture diagnostics.
    struct SliceLayer
    {
        std::shared_ptr<const SliceScene> scene;
        LayerInterval interval;

        std::vector<RegionSet> parts{}, supports{};

        /// Absent on section failure.
        std::optional<LayerGeometry> geometry{};

        /// O(1). No final areas for incomplete or numerically unresolved data.
        [[nodiscard]] std::optional<LayerAreas> areas() const noexcept;

        /**
         * @brief Map EdgeUse::source to its solid and face in O(log(S+1))
         *        time for S solids. The layer must be unmodified.
         * @throws std::out_of_range if the source is absent.
         */
        [[nodiscard]] LayerSource source(std::size_t id) const;
    };

    /**
     * @brief Slice the actual midpoint of one zero-based layer in mm.
     * @pre Use an immutable capture with valid world bounds per solid.
     * @throws std::invalid_argument for a null or invalid scene.
     * @throws std::out_of_range for an invalid layer index.
     * @throws std::logic_error for inconsistent Boolean winding.
     *
     * All origins retain their own diagnostics. Allocation errors propagate.
     * Besides sectioning, classification and one overlay, processing S solids
     * and H half-edges takes O(S+H) time and space. No other layers are built.
     */
    [[nodiscard]] SliceLayer sliceLayer(
        std::shared_ptr<const SliceScene> scene,
        std::size_t index
    );

    /// Midpoint estimates. The plan includes empty intervals from the bed.
    struct StackMetrics
    {
        std::uint64_t revision;

        LayerPlan plan;

        /// Indexed as plan.at(i), in mm^2.
        std::vector<LayerAreas> layers{};

        /// Sum of nonempty interval thicknesses.
        double sampledHeightMm = 0;

        double partsMm3 = 0;

        /// Union of supports, including overlap.
        double supportsMm3 = 0;

        double overlapMm3 = 0;

        /// Support material outside the parts.
        double addedMm3 = 0;

        /// Union of parts and supports.
        double totalMm3 = 0;

        [[nodiscard]] double totalMl() const noexcept
        {
            return totalMm3 / 1000.0;
        }

        [[nodiscard]] double addedMl() const noexcept
        {
            return addedMm3 / 1000.0;
        }
    };

    struct StackFailure
    {
        enum class Reason
        {
            InvalidScene,
            InspectionOnly,
            InvalidSection,
            UnresolvedArea,
            NumericRange
        };

        Reason reason;

        /// Zero-based for local failures.
        std::optional<std::size_t> layer{};
    };

    using StackResult = std::variant<
        StackMetrics,
        StackFailure
    >;

    /**
     * @brief Integrate an immutable scene from Z = 0 to plan.top() in mm.
     * @return Complete metrics or the first failure, never partial volumes.
     * @throws std::logic_error for inconsistent Boolean topology.
     *
     * Storage errors propagate. Each of N layers is sliced once.
     * Overlap may require one extra linear boundary walk per layer.
     * Storage is O(N) area records plus one layer of working geometry.
     */
    [[nodiscard]] StackResult measureStack(
        std::shared_ptr<const SliceScene> scene
    );
}