#include "Contours.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>
#include <utility>

namespace slicer::slicing
{
    namespace
    {
        // =====================================================
        // DIRECTED GRAPH NODE
        // =====================================================

        struct Node
        {
            SectionPoint point;

            std::size_t first;

            std::size_t in = 0;
            std::size_t out = 0;

            std::size_t arrivals = 0;
            std::size_t departures = 0;

            bool blocked = false;
        };

        // =====================================================
        // SIGNED DISTANCE CLASSIFICATION
        // =====================================================

        // Signed distance to the supporting line, in mm.
        // Zero includes uncertainty and never authorizes welding.
        int side(
            const SectionSegment& s,
            const SectionPoint& p
        )
        {
            const double dx =
                s.to.x - s.from.x;

            const double dy =
                s.to.y - s.from.y;

            const double x =
                p.x - s.from.x;

            const double y =
                p.y - s.from.y;

            const double length =
                std::hypot(dx, dy);

            if (!std::isnormal(length))
            {
                return 0;
            }

            const double d =
                (dx / length) * y -
                (dy / length) * x;

            if (!std::isfinite(d))
            {
                return 0;
            }

            using Limits =
                std::numeric_limits<double>;

            const double scale = (std::max)({
                length,
                std::abs(x),
                std::abs(y)
            });

            const double tol =
                16 * (
                    Limits::epsilon() * scale +
                    Limits::denorm_min()
                );

            return (d > tol) - (d < -tol);
        }

        // =====================================================
        // HORIZONTAL INTERVALS
        // =====================================================

        double left(const SectionSegment& s)
        {
            return (std::min)(
                s.from.x,
                s.to.x
            );
        }

        double right(const SectionSegment& s)
        {
            return (std::max)(
                s.from.x,
                s.to.x
            );
        }

        // =====================================================
        // SEGMENT INTERSECTION CLASSIFICATION
        // =====================================================

        // The caller already checked overlap in X.
        std::optional<ContourIssue> conflict(
            const SectionSegment& a,
            const SectionSegment& b
        )
        {
            const auto [ay, by] = std::minmax(
                a.from.y,
                a.to.y
            );

            const auto [cy, dy] = std::minmax(
                b.from.y,
                b.to.y
            );

            const double low =
                (std::max)(ay, cy);

            const double high =
                (std::min)(by, dy);

            if (low > high)
            {
                return std::nullopt;
            }

            const int u = side(a, b.from);
            const int v = side(a, b.to);

            const int w = side(b, a.from);
            const int t = side(b, a.to);

            // Both endpoints lie strictly
            // on the same side of a supporting line.
            if (u * v > 0 || w * t > 0)
            {
                return std::nullopt;
            }

            // Proper interior intersection.
            if (u * v < 0 && w * t < 0)
            {
                return ContourIssue::Crossing;
            }

            const bool shared =
                a.from.key == b.from.key ||
                a.from.key == b.to.key ||
                a.to.key == b.from.key ||
                a.to.key == b.to.key;

            // Adjacent edges can meet at a regular
            // corner or continue straight across a
            // triangle seam. Reject possible backtracking.
            if (shared)
            {
                const auto alongX = [](const SectionSegment& edge)
                {
                    return std::abs(edge.to.x - edge.from.x) >=
                           std::abs(edge.to.y - edge.from.y);
                };

                const bool splitX =
                    (std::max)(left(a), left(b)) ==
                    (std::min)(right(a), right(b));

                const bool splitY = low == high;

                // Consecutive edges strictly separated on their
                // major axis can only meet at the shared endpoint.
                const bool separated =
                    (splitX && splitY) ||
                    (splitX && alongX(a) && alongX(b)) ||
                    (splitY && !alongX(a) && !alongX(b));

                if (
                    separated ||
                    u ||
                    v ||
                    w ||
                    t
                )
                {
                    return std::nullopt;
                }
            }

            return ContourIssue::ContactOrAmbiguity;
        }
    }

    // =========================================================
    // CONTOUR RECONSTRUCTION
    // =========================================================

    ContourSet buildContours(
        MeshSection section
    )
    {
        if (!std::isfinite(section.z))
        {
            throw std::invalid_argument(
                "Non-finite section plane."
            );
        }

        ContourSet result{
            std::move(section)
        };

        const auto& edges =
            result.section.segments;

        const auto n = edges.size();

        std::map<SectionKey, Node> nodes;

        std::vector<std::size_t> next(n, n);

        std::vector<std::size_t> order;

        // =====================================================
        // VERTEX REGISTRATION
        // =====================================================

        const auto bind = [&](
            const SectionPoint& p,
            std::size_t i
        ) -> Node&
        {
            if (
                !std::isfinite(p.x) ||
                !std::isfinite(p.y)
            )
            {
                throw std::invalid_argument(
                    "Non-finite section point."
                );
            }

            auto& node = nodes.try_emplace(
                p.key,
                Node{p, i}
            ).first->second;

            // A shared indexed edge must always
            // reproduce exactly the same intersection.
            if (
                node.point.x != p.x ||
                node.point.y != p.y
            )
            {
                node.blocked = true;

                result.diagnostics.push_back({
                    ContourIssue::KeyMismatch,
                    i,
                    node.first,
                    p.key
                });
            }

            return node;
        };

        // =====================================================
        // GRAPH CONSTRUCTION
        // =====================================================

        for (std::size_t i = 0; i < n; ++i)
        {
            const auto& e = edges[i];

            auto& a = bind(e.from, i);
            auto& b = bind(e.to, i);

            a.out = i;
            b.in = i;

            ++a.departures;
            ++b.arrivals;

            if (
                e.from.key == e.to.key ||
                (
                    e.from.x == e.to.x &&
                    e.from.y == e.to.y
                )
            )
            {
                a.blocked = b.blocked = true;

                result.diagnostics.push_back({
                    ContourIssue::InvalidSegment,
                    i
                });

                continue;
            }

            order.push_back(i);
        }

        // =====================================================
        // DEGREE VALIDATION AND SUCCESSOR MAPPING
        // =====================================================

        // n denotes a missing or rejected successor.
        for (const auto& [key, node] : nodes)
        {
            if (node.blocked)
            {
                continue;
            }

            if (
                node.arrivals == 1 &&
                node.departures == 1
            )
            {
                next[node.in] = node.out;

                continue;
            }

            const auto degree =
                node.arrivals +
                node.departures;

            const auto issue =
                degree == 1
                    ? ContourIssue::OpenEnd
                    : degree == 2
                        ? ContourIssue::WrongDirection
                        : ContourIssue::Branch;

            result.diagnostics.push_back({
                issue,
                node.first,
                {},
                key
            });
        }

        // =====================================================
        // GEOMETRIC CONFLICT DETECTION
        // =====================================================

        // Compare only pairs whose X intervals overlap.
        std::sort(
            order.begin(),
            order.end(),
            [&](auto i, auto j)
            {
                const double a = left(edges[i]);
                const double b = left(edges[j]);

                return a == b ? i < j : a < b;
            }
        );

        for (
            std::size_t p = 0;
            p < order.size();
            ++p
        )
        {
            const auto i = order[p];

            for (
                std::size_t q = p + 1;
                q < order.size();
                ++q
            )
            {
                const auto j = order[q];

                if (
                    left(edges[j]) >
                    right(edges[i])
                )
                {
                    break;
                }

                if (
                    const auto issue = conflict(
                        edges[i],
                        edges[j]
                    )
                )
                {
                    result.diagnostics.push_back({
                        *issue,
                        i,
                        j
                    });

                    next[i] = next[j] = n;
                }
            }
        }

        // =====================================================
        // DIRECTED CYCLE EXTRACTION
        // =====================================================

        // Start each cycle at its smallest key,
        // preserving its winding.
        std::vector<bool> seen(n);

        for (const auto& entry : nodes)
        {
            const auto& node = entry.second;

            if (
                !node.departures ||
                seen[node.out]
            )
            {
                continue;
            }

            Contour path;

            auto i = node.out;

            while (
                i != n &&
                !seen[i]
            )
            {
                seen[i] = true;

                path.push_back(i);

                i = next[i];
            }

            if (
                i == node.out &&
                path.size() >= 3
            )
            {
                result.loops.push_back(
                    std::move(path)
                );
            }
        }

        return result;
    }
}