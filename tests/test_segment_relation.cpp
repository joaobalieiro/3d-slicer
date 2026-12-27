#include "ImportTestSupport.hpp"
#include "slicing/SegmentRelation.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

using namespace slicer;
using namespace slicer::slicing;

namespace
{
    using R = SegmentRelation;

    bool check(Segment2 a, Segment2 b, R expected)
    {
        for (int i = 0; i < 2; ++i)
        {
            for (int j = 0; j < 2; ++j)
            {
                if (classifySegments(a, b) != expected ||
                    classifySegments(b, a) != expected)
                    return false;

                std::swap(b.from, b.to);
            }

            std::swap(a.from, a.to);
        }

        return true;
    }

    bool rejected(Segment2 s)
    {
        try
        {
            (void)classifySegments({{0, 0}, {1, 1}}, s);
        }
        catch (const std::invalid_argument&)
        {
            return true;
        }

        return false;
    }
}

int main()
{
    tests::TestRunner run;

    const auto test = [&](const char* name, Segment2 a, Segment2 b, R r)
    {
        run.run(name, [=] { return check(a, b, r); });
    };

    const Segment2 base{{0, 0}, {4, 0}};
    const Segment2 diagonal{{0, 0}, {4, 4}};
    const double next = std::nextafter(4.0, 5.0);

    test("One-step gap", base, {{next, 0}, {6, 0}}, R::Disjoint);
    test("Parallel with overlapping boxes", diagonal,
         {{0, 1}, {3, 4}}, R::Disjoint);
    test("Intersection outside the segment", diagonal,
         {{0, 2}, {1, 2}}, R::Disjoint);
    test("Shared corner", base, {{4, 0}, {4, 1}}, R::EndpointTouch);
    test("Collinear continuation", diagonal,
         {{4, 4}, {7, 7}}, R::EndpointTouch);
    test("T junction", base, {{2, 0}, {2, 3}}, R::InteriorTouch);
    test("Proper crossing", diagonal, {{0, 4}, {4, 0}}, R::Crossing);
    test("Partial overlap", diagonal, {{2, 2}, {5, 5}}, R::Overlap);
    test("Vertical containment", {{1, -3}, {1, 4}},
         {{1, 0}, {1, 1}}, R::Overlap);
    test("Identical segments", base, base, R::Overlap);

    // n*(n-2) - (n-1)^2 = -1, even if both products round alike.
    constexpr double n = 134217728.0;
    test("Cancellation near a vertex", {{0, 0}, {n, n - 1}},
         {{n - 1, n - 2}, {n - 1, n - 1}}, R::Crossing);

    using Limits = std::numeric_limits<double>;
    const double h = (Limits::max)();
    const double s = Limits::denorm_min();

    test("Overflow in differences", {{-h, -h}, {h, h}},
         {{-h, h}, {h, -h}}, R::Crossing);
    test("Underflow in products", {{0, 0}, {s, s}},
         {{0, s}, {s, 0}}, R::Crossing);
    test("Mixed exponents", {{-h, -h}, {h, h}},
         {{0, s}, {s, 0}}, R::Crossing);

    run.run("Zero length", [] { return rejected({{1, 2}, {1, 2}}); });
    run.run("Non-finite coordinates", []
    {
        return rejected({{Limits::infinity(), 0}, {2, 1}}) &&
               rejected({{0, 1}, {2, Limits::quiet_NaN()}});
    });

    return run.finish();
}