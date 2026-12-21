#pragma once

#include "PrintVolume.hpp"

namespace slicer::scene
{
    /**
     * @brief Derives the closed XY footprint of the print volume.
     * @param volume Validated full spans and height in millimeters.
     * @return World-space bounds centered at the origin, with both
     *         Z coordinates equal to zero, in millimeters.
     *
     * The plate is a planar reference. It has no printable thickness.
     * Time and auxiliary space complexity: O(1).
     */
    [[nodiscard]] inline geometry::AABB buildPlateBounds(
        const PrintVolume& volume
    ) noexcept
    {
        const auto size = volume.dimensions();
        const double halfWidth = size.x * 0.5;
        const double halfDepth = size.y * 0.5;

        return {
            {-halfWidth, -halfDepth, 0.0},
            { halfWidth,  halfDepth, 0.0}
        };
    }
}