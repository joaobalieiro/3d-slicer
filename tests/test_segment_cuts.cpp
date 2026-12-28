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

    auto pairCuts(Segment2 a, Segment2 b)
    {
        const Segment2 edges[]{a, b};
        const SegmentPair pairs[]{{0, 1}, {1, 0}, {0, 1}};
        return buildSegmentCuts(edges, pairs);
    }

    bool single(Segment2 a, Segment2 b, R type, Point2 p)
    {
        for (int i = 0; i < 2; ++i)
        {
            for (int j = 0; j < 2; ++j)
            {
                const auto cuts = pairCuts(a, b);
                if (cuts.size() != 2)
                    return false;

                for (std::size_t k = 0; k < 2; ++k)
                {
                    const auto& c = cuts[k];
                    if (c.edge != k || c.other != 1 - k || c.rank != 0 ||
                        c.relation != type || c.point != p)
                        return false;
                }

                std::swap(b.from, b.to);
            }
            std::swap(a.from, a.to);
        }
        return true;
    }
}

int main()
{
    tests::TestRunner run;
    const Segment2 base{{0, 0}, {4, 0}};

    run.run("Empty input", []
    {
        return buildSegmentCuts({}, {}).empty();
    });

    run.run("Disjoint edges produce no cuts", [=]
    {
        return pairCuts(base, {{5, 0}, {6, 0}}).empty();
    });

    run.run("Shared endpoint", [=]
    {
        return single(base, {{4, 0}, {7, 0}}, R::EndpointTouch, {4, 0});
    });

    run.run("T junction preserves the endpoint", [=]
    {
        return single(base, {{2, 0}, {2, 1}}, R::InteriorTouch, {2, 0});
    });

    run.run("Correctly rounded rational crossing", []
    {
        return single({{0, 0}, {1, 1}}, {{1, 0}, {0, 2}},
                      R::Crossing, {2.0 / 3, 2.0 / 3});
    });

    run.run("Overlap follows each edge direction", [=]
    {
        const auto c = pairCuts(base, {{6, 0}, {2, 0}});
        return c.size() == 4 && c[0].relation == R::Overlap &&
               c[0].point == Point2{2, 0} && c[1].point == Point2{4, 0} &&
               c[2].point == c[1].point && c[3].point == c[0].point &&
               c[0].rank == 0 && c[1].rank == 1 &&
               c[2].rank == 0 && c[3].rank == 1;
    });

    run.run("Identical vertical edges", []
    {
        const Segment2 e{{3, 6}, {3, -1}};
        const auto c = pairCuts(e, e);
        return c.size() == 4 && c[0].point == e.from && c[1].point == e.to;
    });

    run.run("Concurrent cuts retain their sources", [=]
    {
        const Segment2 edges[]{base, {{2, -1}, {2, 1}},
                               {{0, -2}, {4, 2}}, {{2, 0}, {3, 1}}};
        const SegmentPair pairs[]{{0, 3}, {2, 0}, {0, 1}};
        const auto c = buildSegmentCuts(edges, pairs);
        return c.size() == 6 && c[0].other == 1 && c[1].other == 2 &&
               c[2].other == 3 && c[0].rank == 0 &&
               c[1].rank == 0 && c[2].rank == 0;
    });

    run.run("Distinct cuts sharing rounded XY stay ordered", [=]
    {
        const double u = std::nextafter(1.0, 2.0);
        Segment2 edges[]{base, {{1, -1}, {u, 2}},
                         {{1, -1}, {u, 3}}, {{1, 0}, {1, 1}}};
        const SegmentPair pairs[]{{0, 1}, {0, 2}, {0, 3}};
        const auto c = buildSegmentCuts(edges, pairs);
        std::swap(edges[0].from, edges[0].to);
        const auto r = buildSegmentCuts(edges, pairs);
        return c.size() == 6 && r.size() == 6 &&
               c[0].point == c[1].point && c[1].point == c[2].point &&
               c[0].other == 3 && c[1].other == 2 && c[2].other == 1 &&
               c[0].rank == 0 && c[1].rank == 1 && c[2].rank == 2 &&
               r[0].other == 1 && r[1].other == 2 && r[2].other == 3;
    });

    using Limits = std::numeric_limits<double>;
    const double h = (Limits::max)();
    const double s = Limits::denorm_min();

    run.run("Extreme cancellation", [=]
    {
        return single({{-h, -h}, {h, h}}, {{-h, h}, {h, -h}},
                      R::Crossing, {0, 0});
    });

    run.run("Midpoint rounds to even", [=]
    {
        return single({{0, 0}, {3*s, 3*s}}, {{0, 3*s}, {3*s, 0}},
                      R::Crossing, {2*s, 2*s});
    });

    run.run("Mixed scales preserve a subnormal", [=]
    {
        return single({{0, 0}, {h, 0}}, {{0, -s}, {h, h}},
                      R::Crossing, {s, 0});
    });

    run.run("Invalid index", [=]
    {
        const Segment2 edges[]{base};
        const SegmentPair pairs[]{{0, 1}};
        try { (void)buildSegmentCuts(edges, pairs); }
        catch (const std::out_of_range&) { return true; }
        return false;
    });

    run.run("Self-pair", [=]
    {
        const Segment2 edges[]{base};
        const SegmentPair pairs[]{{0, 0}};
        try { (void)buildSegmentCuts(edges, pairs); }
        catch (const std::invalid_argument&) { return true; }
        return false;
    });

    run.run("Degenerate input", [=]
    {
        try { (void)pairCuts(base, {{1, 1}, {1, 1}}); }
        catch (const std::invalid_argument&) { return true; }
        return false;
    });

    run.run("Compare exact crossing height before rounding", []
    {
        const Segment2 a{{0, 0}, {1, 1}};
        const Segment2 b{{1, 0}, {0, 2}};
        const double y = 2.0 / 3.0;
        return crossingAbove(a, b, y) &&
               !crossingAbove(b, a, std::nextafter(y, 1.0)) &&
               !crossingAbove(a, {{0, 1}, {1, 0}}, 0.5);
    });

    run.run("Height comparison requires a proper crossing", [=]
    {
        try { (void)crossingAbove(base, {{4, 0}, {5, 1}}, 0); }
        catch (const std::invalid_argument&) { return true; }
        return false;
    });

    run.run("Non-finite comparison heights are invalid", [=]
    {
        try { (void)crossingAbove(base, {{2, -1}, {2, 1}}, Limits::infinity()); }
        catch (const std::invalid_argument&) { return true; }
        return false;
    });

    return run.finish();
}