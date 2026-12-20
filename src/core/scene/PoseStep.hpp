#pragma once

#include "Transform.hpp"

#include <cmath>
#include <stdexcept>

namespace slicer::scene {

/**
 * @brief Applies incremental transformations in world coordinates.
 *
 * Preserves the original pose and returns a transformed copy.
 * Translation distances are expressed in millimeters.
 * Rotation angles are expressed in radians.
 */
struct PoseStep final
{
    /**
     * @brief Translates a pose along the world axes.
     *
     * @throws std::invalid_argument If the resulting translation
     * contains non-finite coordinates.
     */
    [[nodiscard]]
    static Transform::Pose translated(
        const Transform::Pose& current,
        const math::Vector3& displacement)
    {
        auto result = current;

        result.translation.x += displacement.x;
        result.translation.y += displacement.y;
        result.translation.z += displacement.z;

        if (!std::isfinite(result.translation.x) ||
            !std::isfinite(result.translation.y) ||
            !std::isfinite(result.translation.z))
        {
            throw std::invalid_argument(
                "Translation must be finite.");
        }

        return result;
    }

    /**
     * @brief Rotates a pose around a world-space axis.
     *
     * The rotation is applied around the object's existing pivot.
     *
     * @throws std::invalid_argument If the angle is non-finite.
     */
    [[nodiscard]]
    static Transform::Pose rotated(
        const Transform::Pose& current,
        const math::Vector3& axis,
        double angleRadians)
    {
        if (!std::isfinite(angleRadians))
        {
            throw std::invalid_argument(
                "Rotation angle must be finite.");
        }

        auto result = current;

        const auto delta =
            math::Quaternion::fromAxisAngle(
                axis, angleRadians);

        result.rotation = delta.compose(current.rotation);

        return result;
    }
};

} // namespace slicer::scene