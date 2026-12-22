#pragma once

#include <cmath>
#include <cstddef>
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

    /**
     * @brief Radii and vertical heights in mm,
     *        followed by radial resolution.
     */
    struct SupportProfile
    {
        double footRadius;
        double shaftRadius;
        double tipRadius;

        double footHeight;
        double footTaperHeight;
        double tipTaperHeight;
        double tipHeight;

        std::size_t segments;
    };

    /**
     * @brief Builds a single closed mesh from six horizontal rings.
     *
     * @param anchor Original surface binding.
     * @param object Current owner or pose preview.
     * @param base Fixed or projected position on the bed.
     * @param p Positive dimensions with foot > shaft > tip in radius,
     *        space for a positive shaft height and at least three sides.
     * @param scene Session with an active print volume.
     *
     * @return Independent world-space mesh in mm.
     *         No collision or union test.
     *
     * @throws std::invalid_argument For invalid placement
     *         or dimensions.
     * @throws std::out_of_range If the mesh exceeds
     *         the print volume.
     * @throws std::domain_error For collapsed or reversed faces.
     * @throws std::overflow_error For unrepresentable geometry.
     * @throws std::length_error If storage capacity
     *         would be exceeded.
     * @throws std::bad_alloc If allocation fails.
     *
     * Time and output space are O(N) for N radial segments.
     */
    [[nodiscard]] inline geometry::Mesh makeProfiledSupport(
        const SupportAnchor& anchor,
        const ObjectState& object,
        const SupportBase& base,
        const SupportProfile& p,
        const SceneState& scene)
    {
        // =====================================================
        // PROFILE VALIDATION
        // =====================================================

        if (!std::isfinite(p.footRadius) ||
            !(p.footRadius > p.shaftRadius &&
              p.shaftRadius > p.tipRadius &&
              p.tipRadius > 0.0) ||
            p.segments < 3)
        {
            throw std::invalid_argument(
                "Invalid support radii or resolution."
            );
        }

        // =====================================================
        // PLACEMENT VALIDATION
        // =====================================================

        const auto placement = evaluateSupportBase(
            anchor,
            object,
            base,
            p.footRadius,
            scene
        );

        if (!placement.ready())
        {
            throw std::invalid_argument(
                "Invalid support placement."
            );
        }

        const auto& axis = *placement.axis;

        const auto& start = axis.base;
        const auto& end = axis.contact;

        const double h = end.z;

        // =====================================================
        // SECTION HEIGHTS
        // =====================================================

        // Measure the foot from the bed and
        // the tip from the contact.
        const double z1 = p.footHeight;

        const double z2 =
            z1 + p.footTaperHeight;

        const double z4 =
            h - p.tipHeight;

        const double z3 =
            z4 - p.tipTaperHeight;

        // Strict ordering also rejects non-finite dimensions
        // and transitions lost to floating-point rounding.
        if (!(0.0 < z1 &&
              z1 < z2 &&
              z2 < z3 &&
              z3 < z4 &&
              z4 < h))
        {
            throw std::invalid_argument(
                "Support sections do not fit."
            );
        }

        // =====================================================
        // CENTERLINE INTERPOLATION
        // =====================================================

        const auto center = [&](double z)
        {
            const double t = z / h;

            return math::Vector3{
                std::lerp(start.x, end.x, t),
                std::lerp(start.y, end.y, t),
                z
            };
        };

        // =====================================================
        // CONTINUOUS SUPPORT PROFILE
        // =====================================================

        const geometry::ProfileRing rings[]{
            {start,      p.footRadius},
            {center(z1), p.footRadius},
            {center(z2), p.shaftRadius},
            {center(z3), p.shaftRadius},
            {center(z4), p.tipRadius},
            {end,        p.tipRadius}
        };

        auto mesh = geometry::makeRingMesh(
            rings,
            p.segments,
            geometry::RingPlane::ParallelToBed
        );

        // =====================================================
        // COMPLETE GEOMETRY VALIDATION
        // =====================================================

        // An intermediate ring can protrude even
        // when both ends fit.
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