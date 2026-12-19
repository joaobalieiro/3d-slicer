#pragma once

#include <cmath>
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
         * @brief Builds a candidate without modifying the active object.
         *
         * @param current Validated pose of the selected object.
         * @return Updated pose with the original local scale.
         *
         * @throws std::invalid_argument for non-finite input.
         *
         * Translation-only edits preserve the original quaternion.
         * Partial angle edits use the canonical Euler representation.
         *
         * Matrix and bounds validation remain the responsibility
         * of ObjectState and the viewport.
         *
         * Time complexity: O(1).
         * Auxiliary space complexity: O(1).
         */
        Transform::Pose applyTo(const Transform::Pose& current) const
        {
            auto result = current;

            result.translation =
                translationMm.merge(current.translation);

            if (rotationRadians.hasValue())
            {
                const auto angles = rotationRadians.merge(
                    current.rotation.toEuler()
                );

                result.rotation =
                    math::Quaternion::fromEuler(angles);
            }

            return result;
        }
    };
}