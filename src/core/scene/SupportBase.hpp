#pragma once

#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <variant>

#include "SceneState.hpp"
#include "SupportAnchor.hpp"

namespace slicer::scene
{
    /**
     * @brief Follow the current contact in XY.
     */
    struct ProjectedBase {};

    /**
     * @brief Keep an absolute XY position on the bed in mm.
     */
    struct FixedBase
    {
        double x;
        double y;
    };

    /**
     * @brief Default construction selects vertical projection.
     */
    using SupportBase = std::variant<ProjectedBase, FixedBase>;

    /**
     * @brief Transient world-space centerline in mm,
     *        from bed to contact.
     */
    struct SupportAxis
    {
        math::Vector3 base;
        math::Vector3 contact;
        double length;
    };

    /**
     * @brief First placement issue, independent of
     *        solid collision checks.
     */
    enum class BaseStatus
    {
        Ready,
        StaleAnchor,
        InvalidXY,
        InvalidRadius,
        NoPlate,
        ContactNotAboveBed,
        ContactOutsideVolume,
        FootOutsidePlate,
        NumericOverflow
    };

    /**
     * @brief An invalid placement may still have
     *        a drawable preview.
     */
    struct BaseEvaluation
    {
        BaseStatus status;
        std::optional<SupportAxis> axis;

        /**
         * @return True if the axis and circular footprint
         *         pass placement checks.
         */
        [[nodiscard]] bool ready() const noexcept
        {
            return status == BaseStatus::Ready &&
                   axis.has_value();
        }
    };

    /**
     * @brief Recomputes placement without changing
     *        the anchor or base policy.
     *
     * @param anchor Original surface binding.
     * @param object Current owner or tentative pose copy.
     * @param base Vertical projection or fixed world XY in mm.
     * @param footRadius Radius of the circular bed footprint in mm.
     * @param scene Session providing the current optional print volume.
     *
     * @return Placement status and the axis whenever representable.
     *
     * A positive contact height is required even for inclined supports.
     * The closed footprint may touch the plate boundary.
     *
     * This check excludes shaft thickness, tip geometry
     * and mesh collisions.
     *
     * Time and auxiliary space complexity are O(1).
     */
    [[nodiscard]] inline BaseEvaluation evaluateSupportBase(
        const SupportAnchor& anchor,
        const ObjectState& object,
        const SupportBase& base,
        double footRadius,
        const SceneState& scene)
    {
        // =====================================================
        // RESOLVE SURFACE CONTACT
        // =====================================================

        std::optional<math::Vector3> contact;

        try
        {
            contact = anchor.worldPoint(object);
        }
        catch (const std::overflow_error&)
        {
            return {
                BaseStatus::NumericOverflow,
                std::nullopt
            };
        }

        if (!contact)
        {
            return {
                BaseStatus::StaleAnchor,
                std::nullopt
            };
        }

        // =====================================================
        // RESOLVE BASE POSITION
        // =====================================================

        math::Vector3 origin{
            contact->x,
            contact->y,
            0.0
        };

        if (const auto* fixed = std::get_if<FixedBase>(&base))
        {
            if (!std::isfinite(fixed->x) ||
                !std::isfinite(fixed->y))
            {
                return {
                    BaseStatus::InvalidXY,
                    std::nullopt
                };
            }

            origin = {
                fixed->x,
                fixed->y,
                0.0
            };
        }

        // =====================================================
        // SUPPORT LENGTH
        // =====================================================

        const double length = std::hypot(
            contact->x - origin.x,
            contact->y - origin.y,
            contact->z
        );

        if (!std::isfinite(length))
        {
            return {
                BaseStatus::NumericOverflow,
                std::nullopt
            };
        }

        const SupportAxis axis{
            origin,
            *contact,
            length
        };

        // =====================================================
        // INPUT AND PLATFORM VALIDATION
        // =====================================================

        if (!std::isfinite(footRadius) ||
            footRadius <= 0.0)
        {
            return {
                BaseStatus::InvalidRadius,
                axis
            };
        }

        const auto& volume = scene.printVolume();

        if (!volume)
        {
            return {
                BaseStatus::NoPlate,
                axis
            };
        }

        if (contact->z <= 0.0 || length == 0.0)
        {
            return {
                BaseStatus::ContactNotAboveBed,
                axis
            };
        }

        if (!volume->check({*contact, *contact}).inside())
        {
            return {
                BaseStatus::ContactOutsideVolume,
                axis
            };
        }

        // =====================================================
        // COMPLETE CIRCULAR FOOTPRINT
        // =====================================================

        // Compare |center| + radius <= halfSpan without
        // adding large values or rounding away a tiny
        // positive radius at the boundary.
        const auto fits = [footRadius](
            double center,
            double halfSpan)
        {
            const double offset = std::abs(center);

            return (std::min)(offset, footRadius) <=
                   halfSpan - (std::max)(offset, footRadius);
        };

        const auto plate = buildPlateBounds(*volume);

        if (!fits(origin.x, plate.maximum.x) ||
            !fits(origin.y, plate.maximum.y))
        {
            return {
                BaseStatus::FootOutsidePlate,
                axis
            };
        }

        return {
            BaseStatus::Ready,
            axis
        };
    }
}