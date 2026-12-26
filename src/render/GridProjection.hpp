#pragma once

#include <optional>

#include "math/Matrix.hpp"

namespace slicer::render
{
    /**
     * @brief World-space rays for the visual XY grid.
     *
     * The eye is in mm. Direction coefficients are dimensionless.
     * OpenGL normalized device coordinates increase rightward and up.
     */
    struct GridProjection
    {
        math::Vector3 eye;
        math::Vector3 forward;
        math::Vector3 horizontal;
        math::Vector3 vertical;
    };

    /**
     * @brief Prepares the ray coefficients shared by a frame.
     * @param eye World camera position in mm.
     * @param view Rigid world-to-camera matrix for the same eye.
     * @param projection Symmetric perspective from math::perspective.
     * @return Coefficients for forward + x * horizontal + y * vertical.
     * @throws std::invalid_argument For non-finite eye or basis values
     *         or invalid focal scales.
     * @throws std::overflow_error For unrepresentable coefficients.
     * @pre The view basis is orthonormal.
     * Time and auxiliary space complexity: O(1).
     */
    [[nodiscard]] GridProjection makeGridProjection(
        math::Vector3 eye,
        const math::Matrix4& view,
        const math::Matrix4& projection
    );

    /**
     * @brief Evaluates the background grid independently of mesh clipping.
     * @param grid Coefficients from makeGridProjection.
     * @param x Horizontal NDC coordinate in [-1, 1].
     * @param y Vertical NDC coordinate in [-1, 1].
     * @return Forward intersection with Z = 0 in world mm, or std::nullopt
     *         for invalid coordinates, an unresolved horizon, a nonpositive
     *         depth or an unrepresentable result.
     * Time and auxiliary space complexity: O(1).
     */
    [[nodiscard]] std::optional<math::Vector3> gridPointAt(
        const GridProjection& grid,
        double x,
        double y
    ) noexcept;
}