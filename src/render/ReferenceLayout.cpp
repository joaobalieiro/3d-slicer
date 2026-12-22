#include "ReferenceLayout.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace slicer::render
{
    namespace
    {
        std::optional<AxisSpan> clipAxis(
            const math::Matrix4& vp,
            std::size_t axis
        )
        {
            constexpr double inf = std::numeric_limits<double>::infinity();

            double low = axis == 2 ? 0.0 : -inf;
            double high = inf;

            // For p(t) = t * axis, clip coordinates are column 3
            // plus t times the selected column. Enforce w +/- c >= 0
            // for c in {x, y, z} before perspective division.
            for (std::size_t row = 0; row < 3; ++row)
            {
                for (double sign : {-1.0, 1.0})
                {
                    const double a =
                        vp(3, axis) + sign * vp(row, axis);

                    const double b =
                        vp(3, 3) + sign * vp(row, 3);

                    if (!std::isfinite(a) || !std::isfinite(b))
                    {
                        throw std::overflow_error(
                            "Invalid clip plane."
                        );
                    }

                    // A small nonzero slope can still cross a distant plane.
                    if (a == 0.0)
                    {
                        if (b < 0.0)
                        {
                            return std::nullopt;
                        }

                        continue;
                    }

                    const double bound = -b / a;

                    if (a > 0.0)
                    {
                        low = (std::max)(low, bound);
                    }
                    else
                    {
                        high = (std::min)(high, bound);
                    }

                    if (low >= high)
                    {
                        return std::nullopt;
                    }
                }
            }

            if (!std::isfinite(low) || !std::isfinite(high))
            {
                throw std::overflow_error(
                    "Unrepresentable axis interval."
                );
            }

            return AxisSpan{low, high};
        }
    }

    ReferenceLayout makeReferenceLayout(
        const math::Matrix4& view,
        const math::Matrix4& projection,
        double distanceMm,
        int heightPx
    )
    {
        const double fy = projection(1, 1);

        if (
            heightPx <= 0 ||
            !std::isfinite(distanceMm) ||
            distanceMm <= 0 ||
            !std::isfinite(fy) ||
            fy <= 0
        )
        {
            throw std::invalid_argument(
                "Invalid grid scale parameters."
            );
        }

        // A 32-pixel target is a display preference. Each level
        // promotes the previous major lines to minor lines.
        const double target =
            (distanceMm / heightPx) * (64.0 / fy);

        if (!std::isfinite(target) || target <= 0)
        {
            throw std::overflow_error(
                "Unrepresentable grid scale."
            );
        }

        double step = 10.0;

        while (step < target)
        {
            if (step >= (std::numeric_limits<double>::max)() / 5.0)
            {
                throw std::overflow_error(
                    "Unrepresentable grid spacing."
                );
            }

            step *= 5.0;
        }

        while (step / 5.0 >= target)
        {
            step /= 5.0;
        }

        ReferenceLayout layout{step, 5.0 * step, {}};

        if (!std::isfinite(layout.majorMm))
        {
            throw std::overflow_error(
                "Unrepresentable major grid spacing."
            );
        }

        const auto vp = math::multiply(projection, view);

        for (std::size_t i = 0; i < layout.axes.size(); ++i)
        {
            layout.axes[i] = clipAxis(vp, i);
        }

        return layout;
    }
}