#pragma once

#include <cstddef>
#include <atomic>
#include <exception>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <stop_token>
#include <variant>
#include <vector>

#include "scene/SupportCollection.hpp"

namespace slicer::slicing
{
    /// Cooperative termination. A cancelled job publishes no partial result.
    struct SliceCancelled final : std::exception
    {
        const char* what() const noexcept override { return "Slicing cancelled."; }
    };

    /// One job per counter. The caller owns the optional counter until return.
    /// The counter measures completed sampled layers, excluding capture.
    struct StackControl
    {
        std::stop_token stop{};
        std::atomic<std::size_t>* completed{};

        void checkpoint() const
        {
            if (stop.stop_requested()) throw SliceCancelled{};
        }
        void advance(std::size_t count) const noexcept
        {
            if (completed) completed->store(count,std::memory_order_relaxed);
        }
    };

    /** @brief One geometric integration interval in world millimeters. */
    struct LayerInterval
    {
        std::size_t index; ///< Zero-based, starting at the bed.
        double lower;
        double upper;
        double plane;      ///< Midpoint of the actual interval.

        [[nodiscard]] double thickness() const noexcept
        {
            return upper - lower;
        }
    };

    enum class PlanStatus
    {
        Ready,
        InvalidHeight,
        InvalidTop,
        IndexOverflow,
        InsufficientPrecision
    };

    /**
     * @brief Bed-anchored intervals, computed on demand in O(1) time and space.
     *
     * The last interval ends at the actual top. A residual of one adjacent
     * double above a positive grid boundary is absorbed by that interval.
     * An invalid plan has zero layers and a specific status.
     */
    class LayerPlan final
    {
    public:
        /**
         * @param top Global maximum Z in mm, finite and positive.
         * @param height Nominal layer height in mm, finite and positive.
         */
        LayerPlan(double top, double height) noexcept;

        [[nodiscard]] PlanStatus status() const noexcept { return m_status; }
        [[nodiscard]] std::size_t size() const noexcept { return m_count; }
        [[nodiscard]] double height() const noexcept { return m_height; }
        [[nodiscard]] double top() const noexcept { return m_top; }

        /**
         * @return The interval at a zero-based index, including empty layers.
         * @throws std::out_of_range for an invalid plan or index.
         */
        [[nodiscard]] LayerInterval at(std::size_t index) const;

    private:
        double m_top;
        double m_height;
        std::size_t m_count = 0;
        PlanStatus m_status = PlanStatus::InvalidHeight;
    };

    using PartId = std::uint64_t;

    /**
     * @brief Borrowed input, valid only during synchronous capture.
     * @pre Supply a unique part ID, a committed pose and its saved supports.
     * The mesh owner and the collection must stay alive throughout capture.
     */
    struct SlicePart
    {
        PartId id;
        const scene::ObjectState& object;
        const scene::SupportCollection& supports;
    };

    /** @brief Support IDs are local to their owning part's collection. */
    struct SliceOrigin
    {
        PartId part;
        std::optional<scene::SupportId> support{}; ///< Empty for the part itself.

        bool operator==(const SliceOrigin&) const = default;
    };

    /** @brief Owned world geometry in mm, with original face numbering. */
    struct SliceSolid
    {
        SliceOrigin origin;
        std::shared_ptr<const geometry::Mesh> mesh;
        geometry::AABB bounds; ///< Only vertices referenced by faces.
    };

    enum class SliceIssue
    {
        NoParts,
        DuplicatePartId,
        MissingVolume,
        NoFaces,
        DegenerateFace,
        DuplicateFace,
        NumericOverflow,
        OpenBoundary,
        NonManifoldEdge,
        InconsistentWinding,
        CrossPartSupportChecksPending
    };

    // Keep the exact failure reported by the existing scene APIs.
    using SliceReason = std::variant<
        SliceIssue,
        scene::VolumeCheck,
        scene::BaseStatus,
        scene::BodyStatus,
        scene::Support::Approach
    >;

    /** @brief Global or per-solid issue, with a representative face if known. */
    struct SliceDiagnostic
    {
        SliceReason reason;
        std::optional<SliceOrigin> origin{};
        std::optional<std::size_t> face{};
        std::size_t count = 1;
    };

    enum class SliceState
    {
        Invalid,        ///< No usable stack. Check plan.status() and diagnostics.
        InspectionOnly, ///< Incomplete or suspect input. Never report final metrics.
        Ready           ///< Ready for section construction, not proof of printability.
    };

    /** @brief A self-contained snapshot. Its revision is supplied by the caller. */
    struct SliceScene
    {
        std::uint64_t revision;
        std::optional<scene::PrintVolume> volume;
        std::vector<SliceSolid> solids;
        std::optional<geometry::AABB> bounds;
        LayerPlan plan;
        std::vector<SliceDiagnostic> diagnostics;

        [[nodiscard]] SliceState state() const noexcept;
    };

    /**
     * @brief Capture a committed scene on the thread owning the support caches.
     *
     * @param parts Borrowed parts. Empty support collections are valid.
     * @param session Applied limits. No camera, cut or draft is consulted.
     * @param height Nominal layer height in mm.
     * @param revision Scene and parameter revision for future result matching.
     * @param work Optional cancellation token. Capture does not count layers.
     * @throws SliceCancelled if a stop request is observed.
     * @return Immutable data that can outlive every input. Inspect state()
     *         before using it. Rejected supports are identified and excluded.
     *
     * @pre No concurrent access to the mutable support caches during capture.
     * @throws std::bad_alloc or std::length_error on storage failure.
     *
     * O(V + F log(1+D)) for maximum vertex degree D, plus validation of
     * supports and O(P log P) ID checks for P parts. Storage for geometry
     * and incidence buckets is O(V + F + P), independent of
     * the layer count. This does not certify manifold vertices, global
     * orientation, self-intersections or material occupancy.
     */
    [[nodiscard]] std::shared_ptr<const SliceScene> captureSliceScene(
        std::span<const SlicePart> parts,
        const scene::SceneState& session,
        double height,
        std::uint64_t revision,
        StackControl work = {}
    );

    struct MeshIsland
    {
        std::size_t layer; ///< First unsupported sample, zero-based.
        scene::SupportAnchor anchor;
        math::Vector3 point; ///< Actual entry on the original surface in world mm.
    };

    /// Require positive overlap from the plate through the preceding
    /// sample, with the island's interior point inside that last section.
    [[nodiscard]] bool reachesIsland(
        const scene::SupportResult& body, const LayerPlan& plan,
        const MeshIsland& target, std::stop_token stop = {});

    struct IslandReport
    {
        std::vector<MeshIsland> points;
        std::size_t layers = 0;
        std::size_t unresolvedLayers = 0;
        std::size_t unresolvedPoints = 0;
        bool cancelled = false;
    };

    /**
     * @brief Find newly unsupported mesh regions by direct XY overlap.
     * @param object Pose snapshot. Its immutable mesh must remain alive.
     * @param supports Valid committed support bodies in world mm.
     * @param height Layer thickness in mm, measured from the bed at Z = 0.
     * @param stop Cancellation checked between sections.
     * @return One bound contact per resolved island. Incomplete pairs are
     *         counted separately and never treated as empty layers.
     * Only two adjacent planes and the face schedules are retained.
     * This inspection does not measure strength or certify accessibility.
     */
    [[nodiscard]] IslandReport findMeshIslands(
        const scene::ObjectState& object,
        std::span<const SliceSolid> supports,
        double height,
        std::stop_token stop = {});
}