#include "Regions.hpp"

#include <cmath>
#include <limits>
#include <utility>

namespace slicer::slicing
{
    namespace
    {
        // =====================================================
        // NUMERICAL RELIABILITY
        // =====================================================

        // Relative cancellation filter in mm^2.
        // This does not define a minimum physical feature size.
        bool resolved(
            double value,
            double scale
        )
        {
            constexpr double factor =
                32 * std::numeric_limits<double>::epsilon();

            return
                std::isnormal(value) &&
                std::isfinite(scale) &&
                std::abs(value) > factor * scale;
        }

        // =====================================================
        // COMPENSATED SUMMATION
        // =====================================================

        // Neumaier compensation preserves small contributions
        // when accumulating products with different magnitudes
        // and opposite signs.
        struct Sum
        {
            double main = 0;

            double correction = 0;

            double scale = 0;

            void add(double x)
            {
                const double next = main + x;

                correction +=
                    std::abs(main) >= std::abs(x)
                        ? (main - next) + x
                        : (x - next) + main;

                main = next;

                scale += std::abs(x);
            }

            double area() const
            {
                return (main + correction) * 0.5;
            }
        };

        // =====================================================
        // POINT-IN-POLYGON CLASSIFICATION
        // =====================================================

        // Cast a ray towards positive X.
        // The half-open Y interval counts a crossing at a
        // vertex only once and skips horizontal edges.
        std::optional<bool> inside(
            const ContourSet& set,
            const Contour& loop,
            const SectionPoint& p
        )
        {
            bool odd = false;

            for (auto index : loop)
            {
                const auto& e =
                    set.section.segments[index];

                const auto& a = e.from;
                const auto& b = e.to;

                // Reject edges outside the ray's
                // vertical interval or entirely to its left.
                if (
                    (a.y > p.y) == (b.y > p.y) ||
                    (a.x < p.x && b.x < p.x)
                )
                {
                    continue;
                }

                // The crossing is certainly to the right.
                if (
                    a.x > p.x &&
                    b.x > p.x
                )
                {
                    odd = !odd;

                    continue;
                }

                // det = (b.y - a.y) * (xCrossing - p.x).
                // Determine the crossing direction without
                // explicitly dividing by the edge height.
                const double u =
                    (b.x - a.x) * (p.y - a.y);

                const double v =
                    (b.y - a.y) * (p.x - a.x);

                const double det = u - v;

                if (
                    !resolved(
                        det,
                        std::abs(u) + std::abs(v)
                    )
                )
                {
                    return std::nullopt;
                }

                if ((det > 0) == (b.y > a.y))
                {
                    odd = !odd;
                }
            }

            return odd;
        }
    }

    // =========================================================
    // REGION CLASSIFICATION
    // =========================================================

    RegionSet classifyRegions(
        MeshSection section
    )
    {
        RegionSet result{
            buildContours(std::move(section))
        };

        const auto& set = result.contours;

        // Preserve upstream diagnostics.
        // Partial contours cannot produce final material areas.
        if (!set.clean())
        {
            return result;
        }

        const auto count = set.loops.size();

        const auto& edges =
            set.section.segments;

        std::vector<SectionPoint> left;

        std::vector<RegionBoundary> boundaries;

        left.reserve(count);

        boundaries.reserve(count);

        Sum total;

        // =====================================================
        // SIGNED AREAS AND REPRESENTATIVE POINTS
        // =====================================================

        for (std::size_t i = 0; i < count; ++i)
        {
            const auto& loop = set.loops[i];

            const auto& origin =
                edges[loop.front()].from;

            auto sample = origin;

            Sum local;

            // Translate each loop before forming products.
            // The total preserves the original product scale
            // even across nested holes.
            for (auto index : loop)
            {
                const auto& e = edges[index];

                if (e.from.x < sample.x)
                {
                    sample = e.from;
                }

                const double u =
                    (e.from.x - origin.x) *
                    (e.to.y - origin.y);

                const double v =
                    (e.from.y - origin.y) *
                    (e.to.x - origin.x);

                local.add(u);
                local.add(-v);

                total.add(u);
                total.add(-v);
            }

            if (
                !resolved(
                    local.area(),
                    local.scale * 0.5
                )
            )
            {
                result.diagnostic = RegionDiagnostic{
                    RegionIssue::UncertainArea,
                    i
                };

                return result;
            }

            left.push_back(sample);

            boundaries.push_back({
                local.area()
            });
        }

        // =====================================================
        // CONTAINMENT HIERARCHY
        // =====================================================

        // Clean loops have disjoint boundaries.
        // All containers of a given loop form a chain.
        // Its immediate container has the greatest minimum X.
        for (std::size_t i = 0; i < count; ++i)
        {
            auto& current = boundaries[i];

            for (std::size_t j = 0; j < count; ++j)
            {
                // A strict container must extend farther left
                // than the enclosed contour.
                if (left[j].x >= left[i].x)
                {
                    continue;
                }

                const auto hit = inside(
                    set,
                    set.loops[j],
                    left[i]
                );

                if (!hit.has_value())
                {
                    result.diagnostic = RegionDiagnostic{
                        RegionIssue::UncertainContainment,
                        i,
                        j
                    };

                    return result;
                }

                if (*hit)
                {
                    ++current.depth;

                    if (
                        !current.parent ||
                        left[j].x >
                            left[*current.parent].x
                    )
                    {
                        current.parent = j;
                    }
                }
            }

            // =================================================
            // WINDING VALIDATION
            // =================================================

            // Material boundaries must be counterclockwise.
            // Hole boundaries must be clockwise.
            // Never reverse a contour to manufacture a result.
            if (
                (current.signedArea < 0) !=
                (current.role() == BoundaryRole::Hole)
            )
            {
                result.diagnostic = RegionDiagnostic{
                    RegionIssue::InconsistentWinding,
                    i,
                    current.parent
                };

                return result;
            }
        }

        // =====================================================
        // NET MATERIAL AREA
        // =====================================================

        if (
            count &&
            (
                !resolved(
                    total.area(),
                    total.scale * 0.5
                ) ||
                total.area() < 0
            )
        )
        {
            result.diagnostic = RegionDiagnostic{
                RegionIssue::UncertainArea
            };

            return result;
        }

        // Publish the hierarchy and net area together,
        // including valid empty sections.
        result.boundaries = std::move(boundaries);

        result.area = total.area();

        return result;
    }
}