#include "Contours.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace slicer::slicing
{
    namespace
    {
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

        // Partition only the index list. The full coordinates and source
        // indices still order every bucket, including coincident endpoints.
        template<class Low, class Less>
        void orderProjection(std::vector<std::size_t>& order, Low low, Less less)
        {
            using Id = std::size_t;
            const auto n = order.size();
            if (n < 192)
            {
                std::sort(order.begin(), order.end(), less);
                return;
            }

            double lo = low(order.front()), hi = lo;
            for (const auto i : order)
            {
                const double x = low(i);
                lo = (std::min)(lo, x);
                hi = (std::max)(hi, x);
            }

            const Id count = (std::min)(n / 4, Id{16384});
            const double span = hi - lo;
            if (!std::isnormal(span))
            {
                std::sort(order.begin(), order.end(), less);
                return;
            }

            const double scale = static_cast<double>(count) / span;
            if (!std::isnormal(scale))
            {
                std::sort(order.begin(), order.end(), less);
                return;
            }

            const auto bin = [&](Id i)
            {
                return (std::min)(static_cast<Id>((low(i) - lo) * scale), count - 1);
            };
            std::vector<Id> offsets(count);
            for (Id i : order)
                ++offsets[bin(i)];
            Id sum = 0;
            for (auto& offset : offsets)
                sum += std::exchange(offset, sum);

            std::vector<Id> sorted(n);
            for (Id i : order)
                sorted[offsets[bin(i)]++] = i;
            Id first = 0;
            for (Id last : offsets)
            {
                if (last - first > 1)
                    std::sort(sorted.data() + first, sorted.data() + last, less);
                first = last;
            }
            order.swap(sorted);
        }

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

            // At a shared directed joint one signed distance is exactly
            // zero. If both edges continue across their major axis,
            // intersection and backtracking are both excluded.
            const auto joint = [](const SectionPoint& p, const SectionPoint& q)
            {
                return p.key == q.key && p.x == q.x && p.y == q.y;
            };
            const auto alongX = [](const SectionSegment& edge)
            {
                return std::abs(edge.to.x - edge.from.x) >=
                       std::abs(edge.to.y - edge.from.y);
            };
            const auto separated = [&]
            {
                const bool splitX =
                    (std::max)(left(a), left(b)) == (std::min)(right(a), right(b));
                const bool splitY = low == high;
                return (splitX && splitY) ||
                       (splitX && alongX(a) && alongX(b)) ||
                       (splitY && !alongX(a) && !alongX(b));
            };
            if (joint(a.from, b.to))
            {
                if (separated() || side(a, b.from) || side(b, a.to) || side(b, a.from))
                    return std::nullopt;
                return ContourIssue::ContactOrAmbiguity;
            }
            if (joint(b.from, a.to))
            {
                if (separated() || side(b, a.from) || side(a, b.to) || side(a, b.from))
                    return std::nullopt;
                return ContourIssue::ContactOrAmbiguity;
            }

            const int u = side(a, b.from);
            const int v = side(a, b.to);
            if (u * v > 0) return std::nullopt;

            const int w = side(b, a.from);
            const int t = side(b, a.to);
            if (w * t > 0)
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
                if (
                    separated() ||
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

        if (n == 0) return result;

        std::vector<std::size_t> next(n, n);
        std::vector<std::size_t> roots, order;
        roots.reserve(n);
        order.reserve(n);
        const auto invalid = [](const SectionSegment& e)
        {
            return e.from.key == e.to.key ||
                (e.from.x == e.to.x && e.from.y == e.to.y);
        };

        // Each occurrence points into the original section. Even slots
        // depart, odd slots arrive. Ties follow input registration order.
        {
            std::vector<detail::KeyRef> endpoints;
            endpoints.reserve(2 * n);
            std::vector<ContourDiagnostic> registration;
            for (std::size_t i = 0; i < n; ++i)
            {
                const auto& e = edges[i];
                if (!std::isfinite(e.from.x) || !std::isfinite(e.from.y) ||
                    !std::isfinite(e.to.x) || !std::isfinite(e.to.y))
                    throw std::invalid_argument("Non-finite section point.");
                endpoints.push_back({e.from.key, 2 * i});
                endpoints.push_back({e.to.key, 2 * i + 1});
                if (invalid(e))
                    registration.push_back({ContourIssue::InvalidSegment, i});
                else
                    order.push_back(i);
            }

            detail::orderKeys(endpoints);
            const auto point = [&](std::size_t slot) -> const SectionPoint&
            {
                const auto& edge = edges[slot / 2];
                return slot % 2 ? edge.to : edge.from;
            };

            for (std::size_t i = 0; i < endpoints.size();)
            {
                const auto& first = endpoints[i];
                const auto& p = point(first.slot);
                std::size_t in = n, out = n;
                bool blocked = false;
                auto j = i;
                do
                {
                    const auto slot = endpoints[j].slot;
                    const auto k = slot / 2;
                    const auto& q = point(slot);
                    if (p.x != q.x || p.y != q.y)
                    {
                        blocked = true;
                        registration.push_back({
                            ContourIssue::KeyMismatch, k, first.slot / 2, first.key
                        });
                    }
                    blocked |= invalid(edges[k]);
                    if (slot % 2) in = k;
                    else out = k;
                    ++j;
                }
                while (j < endpoints.size() && endpoints[j].key == first.key);

                // Roots stay in key order even for partial inspections.
                if (out != n) roots.push_back(out);
                if (!blocked)
                {
                    const auto degree = j - i;
                    if (degree == 2 && in != n && out != n)
                        next[in] = out;
                    else
                    {
                        const auto issue = degree == 1 ? ContourIssue::OpenEnd
                            : degree == 2 ? ContourIssue::WrongDirection
                                          : ContourIssue::Branch;
                        result.diagnostics.push_back({issue, first.slot / 2, {}, first.key});
                    }
                }
                i = j;
            }

            // Emit endpoint mismatches before invalid-segment errors on
            // the same edge, and all registration errors before degrees.
            if (!registration.empty())
            {
                const auto rank = [&](const ContourDiagnostic& d)
                {
                    if (!d.node) return 2;
                    return *d.node == edges[d.segment].from.key ? 0 : 1;
                };
                std::sort(registration.begin(), registration.end(), [&](const auto& a, const auto& b)
                {
                    return a.segment == b.segment ? rank(a) < rank(b) : a.segment < b.segment;
                });
                result.diagnostics.insert(result.diagnostics.begin(),
                    registration.begin(), registration.end());
            }
        }

        // =====================================================
        // GEOMETRIC CONFLICT DETECTION
        // =====================================================

        // Keep the canonical X order for diagnostic identity. Switch to Y
        // only if X produces a long run and Y has fewer projected pairs.
        const auto beforeX = [&](std::size_t i, std::size_t j)
        {
            const auto a = left(edges[i]), b = left(edges[j]);
            return a == b ? i < j : a < b;
        };
        orderProjection(order, [&](auto i) { return left(edges[i]); }, beforeX);
        const auto bottom = [](const SectionSegment& e) { return (std::min)(e.from.y, e.to.y); };
        const auto top = [](const SectionSegment& e) { return (std::max)(e.from.y, e.to.y); };
        bool useY = false;
        constexpr std::size_t lookahead = 32;
        double densePairs = 0;
        for (std::size_t p = lookahead; p < order.size(); ++p)
        {
            if (left(edges[order[p]]) > right(edges[order[p - lookahead]])) continue;

            const auto it = order.begin() + static_cast<std::ptrdiff_t>(p);
            const auto limit = right(edges[order[p - lookahead]]);
            const auto last = std::upper_bound(it, order.end(), limit,
                [&](double value, auto k) { return value < left(edges[k]); });
            densePairs += static_cast<double>(last - it) + (lookahead - 1);
        }
        // A rare long edge need not trigger a second sort. Only pay for
        // alternate ordering if long runs alone exceed a linear budget.
        if (densePairs > 16.0 * static_cast<double>(order.size()))
        {
            auto byY = order;
            orderProjection(byY, [&](auto i) { return bottom(edges[i]); }, [&](auto i, auto j)
            {
                const auto a = bottom(edges[i]), b = bottom(edges[j]);
                return a == b ? i < j : a < b;
            });
            // This estimate affects performance only. Endpoints count as
            // overlaps, including zero-width intervals.
            double pairsY = 0;
            for (auto pos = byY.begin(); pos != byY.end() && pairsY < densePairs; ++pos)
            {
                const auto last = std::upper_bound(pos + 1, byY.end(), top(edges[*pos]),
                    [&](double value, auto k) { return value < bottom(edges[k]); });
                pairsY += static_cast<double>(last - (pos + 1));
            }
            if (pairsY < densePairs)
            {
                order.swap(byY);
                useY = true;
            }
        }

        const auto start = result.diagnostics.size();
        const auto scan = [&](auto low, auto high)
        {
            for (std::size_t p = 0; p < order.size(); ++p)
            {
                const auto i = order[p];
                const auto limit = high(edges[i]);
                for (std::size_t q = p + 1; q < order.size(); ++q)
                {
                    const auto j = order[q];
                    if (low(edges[j]) > limit) break;
                    if (useY && (left(edges[j]) > right(edges[i]) ||
                                 left(edges[i]) > right(edges[j]))) continue;

                    const bool flip = useY && beforeX(j, i);
                    const auto a = flip ? j : i;
                    const auto b = flip ? i : j;
                    if (const auto issue = conflict(edges[a], edges[b]))
                    {
                        result.diagnostics.push_back({*issue, a, b});
                        next[i] = next[j] = n;
                    }
                }
            }
        };
        if (useY)
        {
            scan(bottom, top);
            std::sort(result.diagnostics.begin() + static_cast<std::ptrdiff_t>(start),
                      result.diagnostics.end(), [&](const auto& a, const auto& b)
            {
                return a.segment == b.segment ? beforeX(*a.other, *b.other)
                                              : beforeX(a.segment, b.segment);
            });
        }
        else scan(left, right);

        // =====================================================
        // DIRECTED CYCLE EXTRACTION
        // =====================================================

        // Start each cycle at its smallest key,
        // preserving its winding.
        std::vector<bool> seen(n);

        for (const auto root : roots)
        {
            if (seen[root]) continue;

            Contour path;

            auto i = root;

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
                i == root &&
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