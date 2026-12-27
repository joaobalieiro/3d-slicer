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

        int exactSide(Point2 a, Point2 b, Point2 p)
        {
            // Six products need at most 4199 bits. Each slot receives
            // at most 18 terms of magnitude below 2^52 before carries.
            std::array<Word, 162> sum{};

            const auto add = [&](double x, double y)
            {
                const auto u = split(x);
                const auto v = split(y);

                for (std::size_t i = 0; i < 3; ++i)
                {
                    for (std::size_t j = 0; j < 3; ++j)
                    {
                        sum[u.first + v.first + i + j] +=
                            u.digits[i] * v.digits[j];
                    }
                }
            };

            // Expand the determinant before any rounded subtraction.
            add(a.x, b.y);
            add(b.x, p.y);
            add(p.x, a.y);
            add(-a.y, b.x);
            add(-b.y, p.x);
            add(-p.y, a.x);

            constexpr Word base = Word{1} << 26;
            Word carry = 0;
            int sign = 0;

            // Signed remainders have magnitude below base.
            // The highest nonzero digit determines the sign.
            for (Word slot : sum)
            {
                const Word value = slot + carry;
                const Word digit = value % base;
                carry = value / base;

                if (digit != 0)
                {
                    sign = digit > 0 ? 1 : -1;
                }
            }

            return sign;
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
}