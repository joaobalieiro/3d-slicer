#pragma once

#include <array>
#include <optional>

#include "math/Matrix.hpp"

namespace slicer::render
{
    /** @brief Visible interval along one world axis, in millimeters. */
    struct AxisSpan
    {
        double first;
        double last;
    };

    /** @brief Visual references only. Empty spans have no drawable length. */
    struct ReferenceLayout
    {
        double minorMm;
        double majorMm;
        std::array<std::optional<AxisSpan>, 3> axes; // X, Y, positive Z
    };

    /**
     * @brief Clips axes and selects grid spacing at the camera target.
     * @param view Rigid world-to-camera matrix.
     * @param projection Symmetric OpenGL perspective for this frame.
     * @param distanceMm Positive eye-to-target distance in mm.
     * @param heightPx Positive framebuffer height in physical pixels.
     * @return Grid spacing and visible world-axis intervals in mm.
     * @throws std::invalid_argument For invalid dimensions or focal scale.
     * @throws std::overflow_error For unrepresentable layout calculations.
     * @pre Both matrices describe the same finite camera frame.
     * Constant storage. Six plane tests per axis and one step per grid level.
     */
    [[nodiscard]] ReferenceLayout makeReferenceLayout(
        const math::Matrix4& view,
        const math::Matrix4& projection,
        double distanceMm,
        int heightPx
    );
}