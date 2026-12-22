#pragma once

#include <stdexcept>

#include "SupportBase.hpp"
#include "geometry/Frustum.hpp"

namespace slicer::scene
{
    /**
     * @brief Builds a closed support with a flat footprint at Z = 0.
     *
     * @param anchor Original face binding.
     * @param object Current pose of the owner.
     * @param base Projected or fixed bed position.
     * @param profile Bottom and contact radii in mm
     *        and radial resolution.
     * @param scene Current print limits.
     *
     * @return World-space mesh in mm, independent
     *         of the imported mesh.
     *
     * @throws std::invalid_argument For invalid placement
     *         or geometry.
     * @throws std::out_of_range If the mesh exceeds
     *         the print volume.
     * @throws std::overflow_error For unrepresentable
     *         calculations.
     * @throws std::domain_error For collapsed or
     *         reversed faces.
     * @throws std::length_error For excessive container size.
     * @throws std::bad_alloc If memory allocation fails.
     *
     * No collision or solid union is performed.
     *
     * Time and output space are O(N) for N radial segments.
     */
    [[nodiscard]] inline geometry::Mesh makeSupportBody(
        const SupportAnchor& anchor,
        const ObjectState& object,
        const SupportBase& base,
        geometry::FrustumProfile profile,
        const SceneState& scene)
    {
        // =====================================================
        // RESOLVE AND VALIDATE PLACEMENT
        // =====================================================

        const auto placement = evaluateSupportBase(
            anchor,
            object,
            base,
            profile.baseRadius,
            scene
        );

        if (!placement.ready())
        {
            throw std::invalid_argument(
                "Invalid support placement."
            );
        }

        const auto& axis = *placement.axis;

        // =====================================================
        // GENERATE INDEPENDENT GEOMETRY
        // =====================================================

        auto mesh = geometry::makeFrustum(
            axis.base,
            axis.contact,
            profile,
            geometry::RingPlane::ParallelToBed
        );

        // =====================================================
        // COMPLETE MESH VOLUME VALIDATION
        // =====================================================

        // The contact center may fit while
        // the upper ring protrudes.
        const auto bounds =
            geometry::boundingBox(mesh).value();

        if (!scene.printVolume()->check(bounds).inside())
        {
            throw std::out_of_range(
                "Support exceeds the print volume."
            );
        }

        return mesh;
    }
}