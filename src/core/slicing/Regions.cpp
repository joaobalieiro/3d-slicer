#include "Regions.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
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

        struct Bounds
        {
            double left, right, bottom, top;

            bool mayContain(const SectionPoint& p) const
            {
                // Match the strict leftmost test and the half-open Y ray.
                // Equality on the right can still require a predicate.
                return left < p.x && p.x <= right && bottom <= p.y && p.y < top;
            }
        };

        // Partition loop indices only. The original contour and summation
        // orders are observable in areas, diagnostics and parent indices.
        class LoopIndex
        {
            using Id = std::size_t;
            static constexpr Id leafSize = 12;
            const std::vector<Bounds>& boxes;
            std::vector<Id> order;
            std::vector<Bounds> nodes;

            void build(Id first, Id last)
            {
                if (last - first <= leafSize)
                    return;

                auto box = boxes[order[first]];
                for (Id k = first + 1; k < last; ++k)
                {
                    const auto& b = boxes[order[k]];
                    box.left = (std::min)(box.left, b.left);
                    box.right = (std::max)(box.right, b.right);
                    box.bottom = (std::min)(box.bottom, b.bottom);
                    box.top = (std::max)(box.top, b.top);
                }

                const Id mid = first + (last - first) / 2;
                nodes[mid] = box;
                const bool x = box.right * 0.5 - box.left * 0.5 >=
                               box.top * 0.5 - box.bottom * 0.5;
                const auto coordinate = [&](Id i)
                {
                    return x ? boxes[i].left : boxes[i].bottom;
                };
                std::nth_element(order.begin() + first, order.begin() + mid,
                    order.begin() + last, [&](Id a, Id b)
                    {
                        return coordinate(a) < coordinate(b);
                    });
                build(first, mid);
                build(mid, last);
            }

            template<class Visit>
            void query(const SectionPoint& p, Id first, Id last, const Visit& visit) const
            {
                if (last - first <= leafSize)
                {
                    for (Id k = first; k < last; ++k)
                    {
                        const Id i = order.empty() ? k : order[k];
                        if (boxes[i].mayContain(p))
                            visit(i);
                    }
                    return;
                }

                const Id mid = first + (last - first) / 2;
                if (!nodes[mid].mayContain(p))
                    return;
                query(p, first, mid, visit);
                query(p, mid, last, visit);
            }

        public:
            explicit LoopIndex(const std::vector<Bounds>& bounds) : boxes(bounds)
            {
                if (boxes.size() <= leafSize)
                    return;
                order.resize(boxes.size());
                nodes.resize(boxes.size());
                std::iota(order.begin(), order.end(), Id{0});
                build(0, boxes.size());
            }

            template<class Visit>
            void query(const SectionPoint& p, const Visit& visit) const
            {
                query(p, 0, boxes.size(), visit);
            }
        };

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

        std::vector<Bounds> bounds;
        bounds.reserve(count);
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
            Bounds box{origin.x, origin.x, origin.y, origin.y};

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
                box.right = (std::max)(box.right, e.from.x);
                box.bottom = (std::min)(box.bottom, e.from.y);
                box.top = (std::max)(box.top, e.from.y);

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

            box.left = sample.x;
            bounds.push_back(box);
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
        const LoopIndex index(bounds);
        for (std::size_t i = 0; i < count; ++i)
        {
            auto& current = boundaries[i];

            std::size_t uncertain = count;
            index.query(left[i], [&](std::size_t j)
            {
                if (j >= uncertain)
                    return;

                const auto hit = inside(set, set.loops[j], left[i]);
                if (!hit)
                {
                    // Return the first failure in input order.
                    uncertain = j;
                    return;
                }

                if (*hit)
                {
                    ++current.depth;
                    if (!current.parent ||
                        left[j].x > left[*current.parent].x ||
                        (left[j].x == left[*current.parent].x && j < *current.parent))
                        current.parent = j;
                }
            });

            if (uncertain != count)
            {
                result.diagnostic = RegionDiagnostic{
                    RegionIssue::UncertainContainment, i, uncertain
                };
                return result;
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