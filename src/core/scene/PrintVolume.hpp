#pragma once

#include "geometry/MeshGeometry.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace slicer::scene
{
    /** @brief Independent limit violations for a transformed surface. */
    struct VolumeCheck
    {
        bool outsideX;
        bool outsideY;
        bool belowBed;
        bool aboveTop;

        [[nodiscard]] bool inside() const noexcept
        {
            return !outsideX && !outsideY && !belowBed && !aboveTop;
        }
    };

    /**
     * @brief Axis-aligned printing volume, independent of the visual grid.
     *
     * X and Y are full spans centered on the world origin. Z is measured
     * upward from the bed at zero. All dimensions are in millimeters.
     * Absence of a configured volume is represented by std::optional
     * in the caller. Construction never supplies default dimensions.
     */
    class PrintVolume final
    {
    public:
        /**
         * @throws std::invalid_argument for non-positive, non-finite
         *         or unrepresentable half extents.
         */
        explicit PrintVolume(math::Vector3 dimensions)
            : m_size(dimensions)
        {
            if (!std::isfinite(m_size.x) || !(m_size.x * 0.5 > 0.0) ||
                !std::isfinite(m_size.y) || !(m_size.y * 0.5 > 0.0) ||
                !std::isfinite(m_size.z) || !(m_size.z > 0.0))
            {
                throw std::invalid_argument("Enter three positive dimensions in mm.");
            }
        }

        [[nodiscard]] math::Vector3 dimensions() const noexcept
        {
            return m_size;
        }

        /**
         * @brief Tests all six planes in constant time and space.
         * @pre bounds encloses exactly the vertices used by faces,
         *      with finite, ordered coordinates and finite extents.
         *
         * A closed box contains a triangle iff it contains all its
         * vertices. Axis tolerances cover floating-point cancellation
         * at contact without imposing a physical clearance.
         */
        [[nodiscard]] VolumeCheck check(const geometry::AABB& bounds) const noexcept
        {
            const auto& low = bounds.minimum;
            const auto& high = bounds.maximum;
            const auto exceeds = [](double value, double limit, double extent)
            {
                const double scale = (std::max)({1.0, std::abs(limit), extent});
                constexpr double factor =
                    64.0 * std::numeric_limits<double>::epsilon();
                return value > limit && value - limit > factor * scale;
            };

            return {
                exceeds((std::max)(-low.x, high.x), m_size.x * 0.5, high.x - low.x),
                exceeds((std::max)(-low.y, high.y), m_size.y * 0.5, high.y - low.y),
                exceeds(-low.z, 0.0, high.z - low.z),
                exceeds(high.z, m_size.z, high.z - low.z)
            };
        }

    private:
        math::Vector3 m_size;
    };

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