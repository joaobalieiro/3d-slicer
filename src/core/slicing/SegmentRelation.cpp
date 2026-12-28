#include "SegmentRelation.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>

namespace slicer::slicing
{
    namespace
    {
        using Word = std::int64_t;
        using Bits = std::uint64_t;
        using Limits = std::numeric_limits<double>;

        static_assert(Limits::is_iec559 && Limits::digits == 53);

        // In units of 2^-1074, one coordinate is an integer.
        // Three base-2^26 digits hold 53 bits plus up to 25 shift bits.
        struct Coordinate
        {
            std::size_t first;
            std::array<Word, 3> digits;
        };

        Coordinate split(double value)
        {
            constexpr Bits hidden = Bits{1} << 52;
            constexpr Bits mask = (Bits{1} << 26) - 1;

            const Bits bits = std::bit_cast<Bits>(value);
            const Bits exponent = (bits >> 52) & 2047;
            const Bits m = (bits & (hidden - 1)) | (exponent ? hidden : 0);
            const Bits shift = exponent ? exponent - 1 : 0;
            const Bits r = shift % 26;
            const Word sign = (bits >> 63) ? -1 : 1;

            return {
                static_cast<std::size_t>(shift / 26),
                {
                    sign * Word((m << r) & mask),
                    sign * Word((m >> (26 - r)) & mask),
                    sign * Word(m >> (52 - r))
                }
            };
        }

        // Signed base-2^26 arithmetic. One coordinate needs 81 blocks.
        // Use 162 for determinants, 243 for weighted coordinates and
        // 324 for products of determinants. No heap storage per number.
        template<std::size_t N>
        struct Number
        {
            std::array<Word, N> d{};
            std::size_t lo = N, hi = 0;

            template<std::size_t A, std::size_t B>
            void add(const Number<A>& a, const Number<B>& b, Word factor = 1)
            {
                static_assert(A + B <= N);
                if (!a.hi || !b.hi)
                    return;

                lo = (std::min)(lo, a.lo + b.lo);
                hi = (std::max)(hi, a.hi + b.hi - 1);

                for (auto i = a.lo; i < a.hi; ++i)
                    for (auto j = b.lo; j < b.hi; ++j)
                        d[i + j] += factor * a.d[i] * b.d[j];
            }

            // Balanced digits keep the leading block significant.
            int balance()
            {
                constexpr Word base = Word{1} << 26;
                Word carry = 0;
                for (auto i = lo; i < hi || carry; ++i)
                {
                    const Word value = d[i] + carry;
                    carry = (value + base / 2) >> 26;
                    d[i] = value - carry * base;
                    if (i == hi)
                        ++hi;
                }

                while (hi && !d[hi - 1])
                    --hi;
                while (lo < hi && !d[lo])
                    ++lo;

                return hi ? (d[hi - 1] > 0 ? 1 : -1) : 0;
            }

            double leading(std::size_t scale) const
            {
                double value = 0;
                const auto first = hi > 3 ? hi - 3 : 0;
                for (auto i = hi; i > first; --i)
                    value = std::ldexp(value, 26) + double(d[i - 1]);

                return std::ldexp(value, 26 * (int(first) - int(scale)));
            }
        };

        Number<81> scalar(double x)
        {
            Number<81> result;
            if (x == 0)
                return result;

            const auto s = split(x);
            result.lo = s.first;
            result.hi = s.first + 3;
            std::copy_n(s.digits.begin(), 3, result.d.begin() + s.first);
            return result;
        }

        using Area = Number<162>;

        Area determinant(Point2 a, Point2 b, Point2 p)
        {
            Area result;
            result.add(scalar(a.x), scalar(b.y));
            result.add(scalar(b.x), scalar(p.y));
            result.add(scalar(p.x), scalar(a.y));
            result.add(scalar(a.y), scalar(b.x), -1);
            result.add(scalar(b.y), scalar(p.x), -1);
            result.add(scalar(p.y), scalar(a.x), -1);
            return result;
        }

        int exactSide(Point2 a, Point2 b, Point2 p)
        {
            return determinant(a, b, p).balance();
        }

        int compare(double a, double b)
        {
            return (a > b) - (a < b);
        }

        int side(Point2 a, Point2 b, Point2 p)
        {
            if (p == a || p == b)
                return 0;

            if (a.x == b.x)
                return compare(a.y, b.y) * compare(p.x, a.x);

            if (a.y == b.y)
                return compare(b.x, a.x) * compare(p.y, a.y);

            const double u = (b.x - a.x) * (p.y - a.y);
            const double v = (b.y - a.y) * (p.x - a.x);
            const double d = u - v;

            // A conservative roundoff bound, not a geometric tolerance.
            const double bound =
                16 * Limits::epsilon() * (std::abs(u) + std::abs(v));

            if (std::isnormal(bound) && std::isfinite(d) &&
                std::abs(d) > bound)
            {
                return d > 0 ? 1 : -1;
            }

            return exactSide(a, b, p);
        }

        int projection(double a, double b, double c, double d)
        {
            const auto [lo, hi] = std::minmax(a, b);
            const auto [left, right] = std::minmax(c, d);
            return compare((std::min)(hi, right), (std::max)(lo, left));
        }

        bool valid(const Segment2& s)
        {
            return std::isfinite(s.from.x) && std::isfinite(s.from.y) &&
                   std::isfinite(s.to.x) && std::isfinite(s.to.y) &&
                   s.from != s.to;
        }
    }

    int orient2D(const Segment2& s, Point2 p)
    {
        if (!valid(s) || !std::isfinite(p.x) || !std::isfinite(p.y))
            throw std::invalid_argument("Invalid orientation input.");

        return side(s.from, s.to, p);
    }

    SegmentRelation classifySegments(const Segment2& a, const Segment2& b)
    {
        using R = SegmentRelation;

        if (!valid(a) || !valid(b))
            throw std::invalid_argument("Invalid planar segment.");

        const int x = projection(a.from.x, a.to.x, b.from.x, b.to.x);
        const int y = projection(a.from.y, a.to.y, b.from.y, b.to.y);

        if (x < 0 || y < 0)
            return R::Disjoint;

        const int u = side(a.from, a.to, b.from);
        const int v = side(a.from, a.to, b.to);

        if (u * v > 0)
            return R::Disjoint;

        if (u == 0 && v == 0)
            return x > 0 || y > 0 ? R::Overlap : R::EndpointTouch;

        if (a.from == b.from || a.from == b.to ||
            a.to == b.from || a.to == b.to)
            return R::EndpointTouch;

        const int w = side(b.from, b.to, a.from);
        const int t = side(b.from, b.to, a.to);

        if (w * t > 0)
            return R::Disjoint;

        if (u * v < 0 && w * t < 0)
            return R::Crossing;

        return R::InteriorTouch;
    }

    namespace
    {
        struct Weights
        {
            Area start, end;
        };

        // P = (start * A + end * B) / (start + end).
        Weights weights(const Segment2& edge, const Segment2& line)
        {
            const auto distance = [&](Point2 p)
            {
                auto a = determinant(line.from, line.to, p);
                if (a.balance() < 0)
                    for (auto i = a.lo; i < a.hi; ++i)
                        a.d[i] = -a.d[i];
                return a;
            };

            return {distance(edge.to), distance(edge.from)};
        }

        double coordinate(double a, double b, const Weights& w)
        {
            if (a == b)
                return a;

            Number<243> n;
            n.add(w.start, scalar(a));
            n.add(w.end, scalar(b));

            if (!n.balance())
                return 0;

            const auto k = (std::max)(w.start.hi, w.end.hi);
            const double den = w.start.leading(k) + w.end.leading(k);

            // The estimate only seeds the exact rounding check.
            const double seed = std::ldexp(
                n.leading(n.hi) / den, 26 * (int(n.hi) - int(k)) - 1074
            );

            const auto [low, high] = std::minmax(a, b);
            double x = std::clamp(seed, low, high);

            // Sign of twice the numerator minus (u + v) * denominator.
            const auto residual = [&](double u, double v)
            {
                auto r = n;
                for (auto i = r.lo; i < r.hi; ++i)
                    r.d[i] *= 2;

                for (double z : {u, v})
                {
                    const auto s = scalar(z);
                    r.add(w.start, s, -1);
                    r.add(w.end, s, -1);
                }
                return r.balance();
            };

            for (;;)
            {
                const int sideOfX = residual(x, x);
                if (!sideOfX)
                    return x;

                const double y = std::nextafter(x, sideOfX > 0 ? high : low);
                const int mid = residual(x, y);
                if (!mid)
                    return (std::bit_cast<Bits>(x) & 1) ? y : x;
                if (mid != sideOfX)
                    return x;
                x = y;
            }
        }

        bool contains(const Segment2& s, Point2 p)
        {
            return projection(s.from.x, s.to.x, p.x, p.x) >= 0 &&
                   projection(s.from.y, s.to.y, p.y, p.y) >= 0 &&
                   side(s.from, s.to, p) == 0;
        }

        // Represent an explicit vertex by a transverse line through it.
        Weights position(std::span<const Segment2> edges, const SegmentCut& c)
        {
            const auto& e = edges[c.edge];
            if (c.relation == SegmentRelation::Crossing)
                return weights(e, edges[c.other]);

            const auto [x, y] = c.point;
            if (e.from.x != e.to.x)
                return weights(e, {{x, 0}, {x, 1}});
            return weights(e, {{0, y}, {1, y}});
        }

        int order(std::span<const Segment2> edges,
                  const SegmentCut& a, const SegmentCut& b)
        {
            const auto& e = edges[a.edge];

            // Rounding is monotone on each axis.
            if (a.point.x != b.point.x)
                return compare(a.point.x, b.point.x) * compare(e.to.x, e.from.x);
            if (a.point.y != b.point.y)
                return compare(a.point.y, b.point.y) * compare(e.to.y, e.from.y);

            if (a.other == b.other ||
                (a.relation != SegmentRelation::Crossing &&
                 b.relation != SegmentRelation::Crossing))
                return 0;

            const auto u = position(edges, a);
            const auto v = position(edges, b);
            Number<324> diff;
            diff.add(u.end, v.start);
            diff.add(v.end, u.start, -1);
            return diff.balance();
        }
    }

    bool crossingAbove(const Segment2& a, const Segment2& b, double y)
    {
        if (!std::isfinite(y) ||
            classifySegments(a, b) != SegmentRelation::Crossing)
            throw std::invalid_argument("Expected a crossing and finite Y.");

        // Test the numerator directly. The denominator is positive.
        const auto w = weights(a, b);
        Number<243> d;
        d.add(w.start, scalar(a.from.y));
        d.add(w.end, scalar(a.to.y));
        d.add(w.start, scalar(y), -1);
        d.add(w.end, scalar(y), -1);
        return d.balance() > 0;
    }

    std::vector<SegmentCut> buildSegmentCuts(
        std::span<const Segment2> edges,
        std::span<const SegmentPair> pairs
    )
    {
        std::vector<SegmentCut> cuts;

        for (const auto& [i, j] : pairs)
        {
            if (i >= edges.size() || j >= edges.size())
                throw std::out_of_range("Invalid segment index.");
            if (i == j)
                throw std::invalid_argument("Self-pair.");

            const auto& a = edges[i];
            const auto& b = edges[j];
            const auto type = classifySegments(a, b);
            if (type == SegmentRelation::Disjoint)
                continue;

            const auto emitCut = [&](Point2 p)
            {
                const auto id = cuts.size() / 2;
                cuts.push_back({i, j, p, type, 0, id});
                cuts.push_back({j, i, p, type, 0, id});
            };

            if (type == SegmentRelation::Crossing)
            {
                const auto w = weights(a, b);
                emitCut({coordinate(a.from.x, a.to.x, w),
                         coordinate(a.from.y, a.to.y, w)});
                continue;
            }

            // A touch or overlap uses only existing endpoints.
            const auto first = cuts.size();
            for (Point2 p : {a.from, a.to, b.from, b.to})
            {
                if (cuts.size() > first && cuts[first].point == p)
                    continue;
                if (contains(a, p) && contains(b, p))
                {
                    emitCut(p);
                    if (type != SegmentRelation::Overlap ||
                        cuts.size() - first == 4)
                        break;
                }
            }
        }

        std::sort(cuts.begin(), cuts.end(), [&](const auto& a, const auto& b)
        {
            if (a.edge != b.edge)
                return a.edge < b.edge;
            const int d = order(edges, a, b);
            if (d)
                return d < 0;
            if (a.other != b.other)
                return a.other < b.other;

            // Keep the same occurrence on both sides of a repeated pair.
            return a.contact < b.contact;
        });

        const auto end = std::unique(cuts.begin(), cuts.end(),
            [](const auto& a, const auto& b)
            {
                return a.edge == b.edge && a.other == b.other &&
                       a.point == b.point;
            });
        cuts.erase(end, cuts.end());

        for (std::size_t i = 1; i < cuts.size(); ++i)
        {
            const auto& prev = cuts[i - 1];
            auto& cur = cuts[i];
            if (cur.edge == prev.edge)
                cur.rank = prev.rank + (order(edges, prev, cur) != 0);
        }
        return cuts;
    }
}