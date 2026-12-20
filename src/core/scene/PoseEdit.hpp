#pragma once

#include <cmath>
#include <numbers>
#include <optional>
#include <stdexcept>

#include "Transform.hpp"

namespace slicer::scene
{
    /**
     * @brief Absolute edits to selected pose components.
     *
     * Missing components retain their original double precision.
     * Translation uses world axes in mm. Euler angles use radians
     * and the existing Rz * Ry * Rx convention.
     *
     * An edit contains no object pointer or mesh data.
     */
    struct PoseEdit
    {
        /**
         * @brief Optional replacements for independent axes.
         *
         * A missing component preserves its current value.
         * Zero is a valid explicit replacement.
         */
        struct Components
        {
            std::optional<double> x;
            std::optional<double> y;
            std::optional<double> z;

            /**
             * @brief Checks whether at least one axis was edited.
             */
            bool hasValue() const noexcept
            {
                return x || y || z;
            }

            /**
             * @brief Merges the specified components with a base vector.
             *
             * @param base Original vector in the corresponding units.
             * @return Vector containing the requested replacements.
             *
             * @throws std::invalid_argument for non-finite components.
             */
            math::Vector3 merge(const math::Vector3& base) const
            {
                const math::Vector3 result{
                    x.value_or(base.x),
                    y.value_or(base.y),
                    z.value_or(base.z)
                };

                if (!std::isfinite(result.x) ||
                    !std::isfinite(result.y) ||
                    !std::isfinite(result.z))
                {
                    throw std::invalid_argument(
                        "Pose values must be finite."
                    );
                }

                return result;
            }
        };

        Components translationMm;
        Components rotationRadians;

        /**
         * @brief Selects an equivalent Euler representation near a prior edit.
         *
         * @param rotation Authoritative unit quaternion.
         * @param reference Previous finite field angles in radians, if any.
         * @return Angles in radians using Rz * Ry * Rx.
         *
         * At a pole only Z - X or Z + X is observable. Keep the last X
         * and recover Z from the observable combination. Away from the
         * poles compare both Euler branches modulo full turns. This
         * function never modifies the quaternion stored by the scene.
         */
        static math::Vector3 anglesForEditing(
            const math::Quaternion& rotation,
            const std::optional<math::Vector3>& reference
        )
        {
            const auto primary = rotation.toEuler();
            if (!reference)
            {
                return primary;
            }

            constexpr double pi = std::numbers::pi;
            const auto wrap = [](double angle)
            {
                return std::remainder(angle, 2.0 * std::numbers::pi);
            };

            const auto& prior = *reference;
            if (!std::isfinite(prior.x) || !std::isfinite(prior.y) ||
                !std::isfinite(prior.z))
            {
                throw std::invalid_argument("Expected finite reference angles.");
            }

            if (std::abs(primary.y) == pi / 2.0)
            {
                const double x = wrap(prior.x);
                return {
                    x,
                    primary.y,
                    wrap(primary.z + (primary.y > 0.0 ? x : -x))
                };
            }

            const math::Vector3 alternate{
                wrap(primary.x + pi),
                wrap(pi - primary.y),
                wrap(primary.z + pi)
            };

            const auto distanceSquared = [&](const math::Vector3& angles)
            {
                const double x = wrap(angles.x - prior.x);
                const double y = wrap(angles.y - prior.y);
                const double z = wrap(angles.z - prior.z);
                return x * x + y * y + z * z;
            };

            return distanceSquared(alternate) < distanceSquared(primary)
                ? alternate
                : primary;
        }

        /**
         * @brief Builds a candidate without modifying the active object.
         *
         * @param current Validated pose of the selected object.
         * @param reference Previously displayed Euler branch in radians.
         * @return Updated pose with the original local scale.
         *
         * @throws std::invalid_argument for non-finite input.
         *
         * Translation-only edits preserve the original quaternion.
         * Partial edits use the displayed branch when available.
         *
         * Matrix and bounds validation remain the responsibility
         * of ObjectState and the viewport.
         *
         * Time complexity: O(1).
         * Auxiliary space complexity: O(1).
         */
        Transform::Pose applyTo(
            const Transform::Pose& current,
            const std::optional<math::Vector3>& reference = std::nullopt
        ) const
        {
            auto result = current;

            result.translation =
                translationMm.merge(current.translation);

            if (rotationRadians.hasValue())
            {
                const auto angles = rotationRadians.merge(
                    anglesForEditing(current.rotation, reference)
                );

                result.rotation =
                    math::Quaternion::fromEuler(angles);
            }

            return result;
        }
    };
}