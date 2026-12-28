#pragma once

#include "BooleanRegions.hpp"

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
}