#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <stop_token>
#include <functional>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>

#include "SupportBody.hpp"

namespace slicer::scene
{
    /**
     * @brief Stable within one collection.
     *        Removed IDs are never reused.
     */
    using SupportId = std::uint64_t;

    /**
     * @brief Body generation result, separate from
     *        placement and collision checks.
     */
    enum class BodyStatus
    {
        NotBuilt,
        Ready,
        InvalidProfile,
        OutsideVolume,
        Degenerate,
        NumericOverflow,
        CapacityExceeded
    };

    /**
     * @brief Snapshot for one pose and print volume,
     *        in world millimeters.
     */
    struct SupportResult
    {
        BaseEvaluation placement;

        BodyStatus status;

        std::shared_ptr<const geometry::Mesh> mesh{};

        geometry::AABB bounds{}; ///< World bounds in mm when ready().

        /**
         * @return True when geometry is available
         *         for this evaluation.
         */
        [[nodiscard]] bool ready() const noexcept
        {
            return placement.ready() &&
                   status == BodyStatus::Ready &&
                   mesh;
        }

        /// Compare the entire solid, including elbows and slanted rings,
        /// with the mesh contact in world mm. This is advisory only.
        [[nodiscard]] bool aboveContact() const noexcept
        {
            if (!ready() || !placement.axis) return false;
            const double top = bounds.maximum.z;
            const double contact = placement.axis->contact.z;
            const double scale = (std::max)({1.0, std::abs(top), std::abs(contact)});
            return top - contact > 32 * std::numeric_limits<double>::epsilon() * scale;
        }
    };

    /**
     * @brief One support definition with a disposable,
     *        single-thread cache.
     *
     * A draft may be evaluated before insertion
     * without changing the scene.
     *
     * Copies share immutable geometry.
     * No imported mesh is retained.
     */
    class Support final
    {
    public:
        /**
         * @param anchor Original face binding.
         * @param base Projected or fixed bed position in mm.
         * @param profile Radii and heights in mm
         *        and radial resolution.
         */
        Support(
            SupportAnchor anchor,
            SupportBase base,
            SupportProfile profile)
            : m_anchor(anchor),
              m_base(base),
              m_profile(profile)
        {
        }

        /**
         * @return Original binding, unchanged by parameter edits.
         */
        [[nodiscard]]
        const SupportAnchor& anchor() const noexcept
        {
            return m_anchor;
        }

        /**
         * @return Base policy and optional fixed coordinates in mm.
         */
        [[nodiscard]]
        const SupportBase& base() const noexcept
        {
            return m_base;
        }

        /**
         * @return Current section dimensions and resolution.
         */
        [[nodiscard]]
        const SupportProfile& profile() const noexcept
        {
            return m_profile;
        }

        /**
         * @brief Checks placement and resolves geometry on demand.
         *
         * @param object Current owner or pose preview.
         * @param scene Session containing the current print limits.
         *
         * @return Current result, with no mesh on failure.
         *
         * @throws std::bad_alloc If geometry allocation fails.
         *
         * O(1) on a cache hit.
         * O(K*N) time and storage for K rings and N sides.
         *
         * Collision checks are outside this operation.
         */
        [[nodiscard]] SupportResult evaluate(
            const ObjectState& object,
            const SceneState& scene
        ) const;

        /** @brief First failed check for the current support. */
        enum class Approach
        {
            Clear,
            Invalid,
            WrongSide,
            Blocked,
            ModelHit,
            PeerHit,
            SelfHit
        };

        /**
         * @brief Tests the body against its owner
         *        in world millimeters.
         *
         * @param object Current owner and validated pose.
         * @param scene Active print limits.
         *
         * @return Clear only for valid placement,
         *         axis and tip contact.
         *
         * @throws std::bad_alloc On allocation failure.
         *
         * O((F + K*N)*K*N*N) worst case including self checks.
         * O(K*N) auxiliary space.
         *
         * Cached per pose. Requires consistent
         * outward face winding.
         */
        [[nodiscard]] Approach clearance(
            const ObjectState& object,
            const SceneState& scene
        ) const;

        /**
         * @brief Checks the current approach for a draft or saved support.
         * @param object Current owner with consistently outward-facing triangles.
         * @param scene Current print limits.
         * @return Contact direction and centerline status.
         * Numeric overflow returns Invalid. Excludes the contact endpoint.
         * O(1) on a pose cache hit, otherwise O(K*F) time
         * and O(K) space for spatial joints.
         */
        [[nodiscard]] Approach approach(
            const ObjectState& object, const SceneState& scene) const;

        /**
         * @brief Releases cached geometry while preserving
         *        the support definition.
         */
        void releaseMesh() noexcept
        {
            m_cache.reset();
            m_trace.reset();
        }

    private:
        struct TraceCache
        {
            math::Matrix4 model;
            Approach path;

            std::optional<Approach> solid{};
        };

        mutable std::optional<TraceCache> m_trace;

        /** @brief Tests a validated axis against the current owner. */
        [[nodiscard]] Approach trace(
            const ObjectState& object, const SupportAxis& axis) const;

        struct Cache
        {
            SupportAxis axis;
            math::Matrix4 pose;

            geometry::AABB bounds;

            std::shared_ptr<const geometry::Mesh> mesh;
        };

        SupportAnchor m_anchor;

        SupportBase m_base;

        SupportProfile m_profile;

        mutable std::optional<Cache> m_cache;
    };

    /**
     * @brief Session supports keyed independently of display order.
     *
     * Insert and edit validate before committing.
     * Erase and selection take O(log S) time for S supports.
     *
     * No pose history is modified.
     */
    class SupportCollection final
    {
    public:
        /**
         * @return Read-only definitions in ID order.
         *         Erase invalidates the removed entry.
         */
        [[nodiscard]]
        const auto& items() const noexcept
        {
            return m_items;
        }

        /**
         * @return Selected ID or std::nullopt.
         */
        [[nodiscard]]
        std::optional<SupportId> selected() const noexcept
        {
            return m_selected;
        }

        /**
         * @param id Existing support ID or std::nullopt
         *        to clear selection.
         *
         * @return False for an unknown ID.
         */
        bool select(std::optional<SupportId> id);

        using LayerCheck = std::function<bool(const SupportResult&)>;

        /// Search ascending routes in world mm. A failed bounded search
        /// does not prove that the selected island is inaccessible.
        [[nodiscard]] std::optional<Support> routeIsland(
            const Support& seed, const ObjectState& object,
            const SceneState& scene, std::stop_token stop = {},
            std::optional<SupportId> ignore = std::nullopt,
            const LayerCheck& layerCheck = {},
            std::optional<Support>* conflict = nullptr
        ) const;

        /**
         * @brief Searches for a one-joint detour
         *        in world millimeters.
         *
         * @param seed Anchor, dimensions and base policy.
         *        Existing draft joints are replaced.
         * @param object Active owner.
         * @param scene Current print limits.
         * @param ignore Original ID when editing.
         *
         * @return Checked draft or no sampled solution.
         *         Preserves explicitly fixed bases.
         *
         * The search does not modify the collection.
         * Failure does not prove that no valid route exists.
         *
         * @throws std::bad_alloc On allocation failure.
         * @throws std::overflow_error On numeric overflow.
         *
         * Performs at most 24 calls to check().
         */
        [[nodiscard]] std::optional<Support> suggest(
            const Support& seed,
            const ObjectState& object,
            const SceneState& scene,
            std::optional<SupportId> ignore = std::nullopt
        ) const;

        /**
         * @brief Checks a draft against its owner
         *        and usable peers.
         *
         * @param draft Proposed support.
         * @param object Current owner.
         * @param scene Current print limits.
         * @param ignore Original ID during editing,
         *        otherwise no exclusion.
         *
         * @return First failure or Clear.
         *         Touching another support is rejected.
         *
         * @throws std::bad_alloc On allocation failure.
         *
         * Scans S peers. For K draft rings and N sides,
         * clipping M peer faces costs O(M*K*N*N) worst case,
         * plus uncached owner checks.
         */
        [[nodiscard]] Support::Approach check(
            const Support& draft,
            const ObjectState& object,
            const SceneState& scene,
            std::optional<SupportId> ignore = std::nullopt
        ) const;

        /**
         * @brief Checks a saved support.
         *
         * @param id Stable support identifier.
         * @param object Current owner.
         * @param scene Current print limits.
         *
         * @return Current collision and placement status.
         *
         * O(log S) on a cache hit.
         */
        [[nodiscard]] Support::Approach status(
            SupportId id,
            const ObjectState& object,
            const SceneState& scene
        ) const;

        /**
         * @brief Validates a draft against the current object and scene.
         *
         * @param draft Proposed support definition.
         * @param object Current owner.
         * @param scene Current print limits.
         *
         * @return New ID or std::nullopt for an invalid draft.
         *
         * @throws std::overflow_error If ID values are exhausted.
         * @throws std::bad_alloc If allocation fails.
         *
         * Cost of check() plus O(log S) insertion.
         */
        [[nodiscard]] std::optional<SupportId> insert(
            Support draft,
            const ObjectState& object,
            const SceneState& scene
        );

        /**
         * @brief Replaces only the base and profile,
         *        retaining the anchor and ID.
         *
         * @param id Existing support identifier.
         * @param base Proposed base policy.
         * @param profile Proposed dimensions and resolution.
         * @param object Current owner.
         * @param scene Current print limits.
         *
         * @return False for a missing ID or invalid edit.
         *         No change on failure.
         *
         * @throws std::bad_alloc If allocation fails.
         *
         * Cost of check() plus O(log S) lookup.
         */
        bool edit(
            SupportId id,
            SupportBase base,
            SupportProfile profile,
            const ObjectState& object,
            const SceneState& scene
        );

        /**
         * @param id Support identifier.
         * @return True if the support existed and was removed.
         */
        bool erase(SupportId id);

        /**
         * @brief Drops selection and caches after successful
         *        model replacement.
         *
         * Old bindings remain inspectable and resolve as stale
         * on the new object.
         *
         * Time O(S).
         * Never call on a failed or cancelled import.
         */
        void modelReplaced() noexcept;

    private:
        friend class PoseHistory;

        std::map<SupportId, Support> m_items;

        std::optional<SupportId> m_selected;

        SupportId m_lastId = 0;

        // Collision results depend on object identity,
        // pose, print limits and collection contents.
        mutable std::shared_ptr<const ObjectState::Identity> m_owner;

        mutable math::Matrix4 m_model;

        mutable math::Vector3 m_size{};

        mutable std::map<SupportId, Support::Approach> m_status;
    };
}