#include "GridProjection.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace slicer::render
{
    namespace
    {
        bool isFinite(const math::Vector3& v) noexcept
        {
            return std::isfinite(v.x) &&
                   std::isfinite(v.y) &&
                   std::isfinite(v.z);
        }
    }

    GridProjection makeGridProjection(
        math::Vector3 eye,
        const math::Matrix4& view,
        const math::Matrix4& projection
    )
    {
        const double fx = projection(0, 0);
        const double fy = projection(1, 1);

        // lookAt stores right, up and negative forward in its rows.
        const math::Vector3 right{view(0, 0), view(0, 1), view(0, 2)};
        const math::Vector3 up{view(1, 0), view(1, 1), view(1, 2)};
        const math::Vector3 forward{-view(2, 0), -view(2, 1), -view(2, 2)};

        if (!isFinite(eye) || !isFinite(right) || !isFinite(up) ||
            !isFinite(forward) || !std::isfinite(fx) || !std::isfinite(fy) ||
            fx <= 0.0 || fy <= 0.0)
        {
            throw std::invalid_argument("Invalid grid camera parameters.");
        }

        const auto horizontal = math::scale(right, 1.0 / fx);
        const auto vertical = math::scale(up, 1.0 / fy);

        if (!isFinite(horizontal) || !isFinite(vertical))
        {
            throw std::overflow_error("Grid projection exceeds the numeric range.");
        }

        return {eye, forward, horizontal, vertical};
    }

    std::optional<math::Vector3> gridPointAt(
        const GridProjection& grid,
        double x,
        double y
    ) noexcept
    {
        if (!std::isfinite(x) || !std::isfinite(y) ||
            std::abs(x) > 1.0 || std::abs(y) > 1.0)
        {
            return std::nullopt;
        }

        const auto dx = math::scale(grid.horizontal, x);
        const auto dy = math::scale(grid.vertical, y);
        const auto d = math::add(grid.forward, math::add(dx, dy));

        // Bound cancellation in the vertical component without
        // imposing a fixed world distance or a minimum view angle.
        const double scale =
            std::abs(grid.forward.z) + std::abs(dx.z) + std::abs(dy.z);
        constexpr double tolerance =
            8.0 * std::numeric_limits<double>::epsilon();

        if (!isFinite(d) || std::abs(d.z) <= tolerance * scale)
        {
            return std::nullopt;
        }

        // The unnormalized ray has unit forward component.
        // Its parameter is camera depth, not Euclidean distance.
        const double depth = -grid.eye.z / d.z;
        if (!std::isfinite(depth) || depth <= 0.0)
        {
            return std::nullopt;
        }

        const math::Vector3 point{
            std::fma(depth, d.x, grid.eye.x),
            std::fma(depth, d.y, grid.eye.y),
            0.0
        };

        if (!isFinite(point))
        {
            return std::nullopt;
        }

        return point;
    }
}