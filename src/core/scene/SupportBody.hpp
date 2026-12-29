#pragma once

#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <vector>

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

        /**
         * @brief Shaft joints in world millimeters,
         *        ordered from the bed toward the contact.
         *
         * Empty storage represents a straight support.
         */
        std::vector<math::Vector3> bends{};

        /** @brief Use a vertical foot and a face-normal tip.
         *  In this mode tip lengths are axial distances in mm.
         *  User joints may rise, run horizontally or descend.
         */
        bool spatial{};

        // A short final taper ends at the exact face anchor.
        bool taperedContact{};

        /**
         * @brief Validates the intermediate shaft joints.
         *
         * @param height Contact height in world millimeters.
         *
         * @return True for finite joints above the bed. Standard
         *         routes also require increasing Z between tapers.
         *
         * Time O(B) for B joints.
         * Auxiliary space O(1).
         */
        [[nodiscard]] bool validBends(
            double height
        ) const noexcept
        {
            double previous =
                footHeight + footTaperHeight;

            const double upper =
                height - tipHeight - tipTaperHeight;

            for (const auto& b : bends)
            {
                if (!std::isfinite(b.x) ||
                    !std::isfinite(b.y) ||
                    !std::isfinite(b.z) ||
                    !(spatial ? b.z > 0 : previous < b.z && b.z < upper))
                {
                    return false;
                }

                previous = b.z;
            }

            return true;
        }
    };

    /// Starting dimensions in mm. Manual profiles need no preset identifier.
    enum class SupportSize { Thin, Medium, Thick };

    [[nodiscard]] inline SupportProfile supportPreset(SupportSize size)
    {
        switch (size)
        {
        case SupportSize::Thin:
            return {1.20, 0.35, 0.15, 0.30, 0.50, 0.60, 0.20, 24};
        case SupportSize::Thick:
            return {2.40, 0.80, 0.40, 0.45, 0.85, 1.00, 0.35, 24};
        default:
            return {1.80, 0.55, 0.25, 0.35, 0.65, 0.75, 0.25, 24};
        }
    }

    /**
     * @brief Builds a spatial sweep with two additional elbows.
     * @param axis Validated world endpoints in mm.
     * @param anchor Original binding on object.
     * @param object Current owner and pose.
     * @param p Spatial profile with validated radii and resolution.
     * @return Closed mesh before volume and collision checks.
     * @throws std::invalid_argument For invalid dimensions.
     * @throws std::domain_error For collapsed or reversed sections.
     * @throws std::overflow_error For unrepresentable geometry.
     * @throws std::length_error For excessive storage.
     * @throws std::bad_alloc On allocation failure.
     * O(K*N) time and space for K rings and N sides.
     */
    [[nodiscard]] geometry::Mesh spatialBody(
        const SupportAxis& axis, const SupportAnchor& anchor,
        const ObjectState& object, const SupportProfile& p);

    /**
     * @brief Builds the world-space shape before print limits are checked.
     *        The editor also draws this shape for an out-of-bounds foot.
     * @param axis Finite bed and surface endpoints, with positive contact Z.
     */
    [[nodiscard]] inline geometry::Mesh profiledBody(
        const SupportAxis& axis,
        const SupportAnchor& anchor,
        const ObjectState& object,
        const SupportProfile& p)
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

        const auto& start = axis.base;
        const auto& end = axis.contact;

        if (p.spatial)
        {
            return spatialBody(axis, anchor, object, p);
        }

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

        if (!p.validBends(h))
        {
            throw std::invalid_argument(
                "Invalid shaft joints."
            );
        }

        const auto center = [](
            math::Vector3 a,
            math::Vector3 b,
            double z
        )
        {
            const double t =
                (z - a.z) / (b.z - a.z);

            return math::Vector3{
                std::lerp(a.x, b.x, t),
                std::lerp(a.y, b.y, t),
                z
            };
        };

        // =====================================================
        // PIECEWISE LINEAR SUPPORT PROFILE
        // =====================================================

        // The first segment determines the foot orientation.
        // The last segment determines the tip orientation.
        const auto& first = p.bends.empty()
            ? end
            : p.bends.front();

        const auto& last = p.bends.empty()
            ? start
            : p.bends.back();

        std::vector<geometry::ProfileRing> rings;

        if (p.bends.size() > rings.max_size() - 6)
        {
            throw std::length_error(
                "Too many support rings."
            );
        }

        rings.reserve(6 + p.bends.size());

        // Foot and lower transition.
        rings.push_back({
            start,
            p.footRadius
        });

        rings.push_back({
            center(start, first, z1),
            p.footRadius
        });

        rings.push_back({
            center(start, first, z2),
            p.shaftRadius
        });

        // Intermediate rings share the same shaft radius.
        // Adjacent sections share their boundary vertices.
        for (const auto& b : p.bends)
        {
            rings.push_back({
                b,
                p.shaftRadius
            });
        }

        // Upper transition and contact tip.
        rings.push_back({
            center(last, end, z3),
            p.shaftRadius
        });

        rings.push_back({
            center(last, end, z4),
            p.tipRadius
        });

        rings.push_back({
            end,
            p.tipRadius
        });

        return geometry::makeRingMesh(
            rings,
            p.segments,
            geometry::RingPlane::ParallelToBed
        );
    }

    /**
     * @brief Builds a closed mesh with one extra ring per shaft joint.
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
     * O(K*N) time and output space for K rings and N sides.
     */
    [[nodiscard]] inline geometry::Mesh makeProfiledSupport(
        const SupportAnchor& anchor,
        const ObjectState& object,
        const SupportBase& base,
        const SupportProfile& p,
        const SceneState& scene)
    {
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

        auto mesh = profiledBody(axis, anchor, object, p);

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