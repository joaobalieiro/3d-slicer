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
        std::size_t halfEdge; ///< Point at origin(h), or edge h/2 with A on left.
    };

    struct ContactMap
    {
        BooleanOverlay overlay;
        std::vector<LayerContact> contacts;
    };

    struct LayerGeometry : ContactMap
    {
        BooleanResult parts, supports, overlap, total;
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

    /// Direct XY coverage only.
    /// A is the upper layer, B the lower one.
    struct LayerTransition : ContactMap
    {
        enum class Coverage
        {
            Unresolved,
            Empty,
            NoOverlap,
            Partial,
            Full
        };

        std::uint64_t revision = 0;

        std::size_t upperIndex = 0;

        /// A intersect B, in mm^2.
        BooleanResult covered;

        /// A minus B, in mm^2.
        BooleanResult exposed;

        struct Region
        {
            /// Resolve with upper.source(source).
            std::size_t source;

            /// Indices in covered.loops.
            std::vector<std::size_t> coveredLoops{};

            /// Indices in exposed.loops.
            std::vector<std::size_t> exposedLoops{};

            [[nodiscard]] Coverage coverage() const noexcept
            {
                if (coveredLoops.empty())
                {
                    return exposedLoops.empty()
                        ? Coverage::Empty
                        : Coverage::NoOverlap;
                }

                return exposedLoops.empty()
                    ? Coverage::Full
                    : Coverage::Partial;
            }

            /// No positive overlap with the preceding sample.
            [[nodiscard]] bool isIsland() const noexcept
            {
                return coverage() == Coverage::NoOverlap;
            }
        };

        /// One entry per connected upper material region.
        /// Empty for empty or unresolved transitions.
        /// Check coverage() first.
        std::vector<Region> regions{};

        [[nodiscard]] Coverage coverage() const noexcept;
    };

    /**
     * @brief Compare adjacent samples of one immutable scene in XY.
     *
     * @pre Use unmodified sliceLayer() results, lower layer first.
     *
     * @throws std::invalid_argument for different scenes or nonadjacent indices.
     *
     * @return Unresolved coverage for incomplete or uncertain results.
     *
     * One projected overlay plus O(H) time and space for H half-edges.
     * No mesh is sliced again. Allocation and topology errors propagate.
     */
    [[nodiscard]] LayerTransition compareLayers(
        const SliceLayer& lower,
        const SliceLayer& upper
    );

    enum class StackMode { MetricsOnly, WithSupport, WithVoids, WithDiagnostics };

    /// Connected free space across the sampled layers.
    struct VoidAnalysis
    {
        struct Region
        {
            std::size_t firstLayer, lastLayer; ///< Inclusive, zero-based.
            double volumeMm3 = 0; ///< Only bounded sections contribute.
            bool bed = false;  ///< Open to the plane at Z = 0.
            bool side = false; ///< Reaches unbounded XY space in another layer.
            bool top = false;  ///< Reaches the final sample.

            [[nodiscard]] bool closed() const noexcept
            {
                return !bed && !side && !top;
            }
        };

        /// For pocket i in layer k, use component[offsets[k] + i].
        std::vector<std::size_t> offsets{0};
        std::vector<std::size_t> component;
        std::vector<Region> regions;
    };

    /// Sampled geometric paths to the bed in the stored XY sections.
    /// A shared face establishes connectivity, regardless of strength.
    struct SupportGraph
    {
        enum class State
        {
            Bed,       ///< First sample overlaps the section at Z = 0.
            Connected, ///< At least one grounded parent.
            Island,    ///< No overlap with the previous sample or bed.
            Floating   ///< Parents exist but none is grounded.
        };

        struct Node
        {
            std::size_t source; ///< Resolve with sliceLayer(scene, k).source().
            std::size_t firstParent, parentCount; ///< Range in parents.
            State state;

            [[nodiscard]] bool grounded() const noexcept
            {
                return state == State::Bed || state == State::Connected;
            }
        };

        /// Nodes of layer k occupy [offsets[k], offsets[k+1]).
        std::vector<std::size_t> offsets{0};
        std::vector<Node> nodes;
        std::vector<std::size_t> parents; ///< Indices in nodes, previous layer only.
    };

    /// Midpoint estimates. The plan includes empty intervals from the bed.
    struct StackMetrics
    {
        std::uint64_t revision;

        LayerPlan plan;

        /// Indexed as plan.at(i), in mm^2.
        std::vector<LayerAreas> layers{};

        /// WithSupport produces either a complete graph or a failure index.
        std::optional<SupportGraph> support{};
        std::optional<std::size_t> unresolvedSupport{};

        std::optional<VoidAnalysis> voids{};
        std::optional<std::size_t> unresolvedVoids{};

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

    /// Section diagnostics only. No material total is inferred from a subset.
    struct StackInspection
    {
        std::size_t checked{}, unresolved{};
        std::optional<std::size_t> first{}; ///< First unresolved sample, zero-based.
    };

    /// Sweep a usable capture, retaining only the current layer and face schedule.
    /// Throws SliceCancelled on cancellation and invalid_argument on an invalid scene.
    [[nodiscard]] StackInspection inspectStack(
        std::shared_ptr<const SliceScene> scene, StackControl work = {});

    /**
     * @brief Integrate an immutable scene from Z = 0 to plan.top() in mm.
     * @return Complete metrics or the first failure, never partial volumes.
     * @throws SliceCancelled if cancelled before publishing the complete stack.
     * @throws std::logic_error for inconsistent Boolean topology.
     *
     * Each of N samples is sliced once, using one SectionSweep per
     * solid. Scheduling storage is linear in the number of source faces.
     * MetricsOnly also stores area records and one working layer.
     * WithSupport also sections Z = 0 and projects consecutive samples.
     * It retains the preceding sections and O(N + V + E) graph data for
     * V regions and E links. Uncertain support leaves volumes available.
     * WithVoids links bounded pockets through shared open faces.
     * WithDiagnostics shares the projection with support tracking.
     * For P pockets, retain O(N + P) void data plus working geometry.
     * A bed opening is reported separately from side and top exits.
     * Uncertain void geometry leaves valid material metrics available.
     * Storage errors propagate.
     */
    [[nodiscard]] StackResult measureStack(
        std::shared_ptr<const SliceScene> scene,
        StackMode mode = StackMode::MetricsOnly,
        StackControl work = {}
    );
}