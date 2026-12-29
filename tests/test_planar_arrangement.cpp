#include "ImportTestSupport.hpp"
#include "slicing/PlanarArrangement.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

using namespace slicer;
using namespace slicer::slicing;

namespace
{
    using Id = std::size_t;
    using Lines = std::vector<Segment2>;

    // Verify that every half-edge belongs to exactly one closed walk.
    std::vector<double> areas(const PlanarArrangement& g)
    {
        std::vector<bool> seen(g.next.size());
        std::vector<double> result;

        for (Id start = 0; start < g.next.size(); ++start)
        {
            if (seen[start])
                continue;

            double sum = 0;
            Id h = start;
            do
            {
                if (seen.at(h) || g.origin(h ^ 1) != g.origin(g.next.at(h)))
                    throw std::logic_error("Invalid boundary walk.");

                seen[h] = true;
                const auto a = g.vertices.at(g.origin(h));
                const auto b = g.vertices.at(g.origin(h ^ 1));
                sum += a.x * b.y - a.y * b.x;
                h = g.next[h];
            }
            while (h != start);

            result.push_back(sum / 2);
        }

        std::sort(result.begin(), result.end());
        return result;
    }

    bool rejectsLine(Segment2 e)
    {
        try { (void)buildArrangement(Lines{e}); }
        catch (const std::invalid_argument&) { return true; }
        return false;
    }
}

int main()
{
    tests::TestRunner run;
    const Segment2 base{{0, 0}, {4, 0}};

    const auto check = [&](const char* name, Lines s, Id v, Id e,
                           Id uses, Id walks, Id collapsed = 0)
    {
        run.run(name, [&]
        {
            const auto g = buildArrangement(s);
            return g.vertices.size() == v && g.edges.size() == e &&
                   g.uses.size() == uses && g.next.size() == 2 * e &&
                   g.collapsed.size() == collapsed && areas(g).size() == walks;
        });
    };

    check("Empty layer", {}, 0, 0, 0, 0);
    check("One edge", {base}, 2, 1, 1, 1);
    check("Shared endpoint", {base, {{4, 0}, {4, 3}}}, 3, 2, 2, 1);
    check("T junction", {base, {{2, 0}, {2, 2}}}, 4, 3, 3, 1);
    check("Proper crossing", {base, {{2, -1}, {2, 1}}}, 5, 4, 4, 1);
    check("Three concurrent lines",
          {base, {{2, -1}, {2, 1}}, {{1, -1}, {3, 1}}}, 7, 6, 6, 1);
    check("Reversed duplicate", {base, {{4, 0}, {0, 0}}}, 2, 1, 2, 1);
    check("Nested overlaps with a transverse cut",
          {{{0, 0}, {6, 0}}, {{5, 0}, {1, 0}}, {{2, 0}, {4, 0}},
           {{3, -1}, {3, 1}}}, 9, 8, 14, 1);

    const double gap = std::nextafter(4.0, 5.0);
    check("One-step gap", {base, {{gap, 0}, {6, 0}}}, 4, 2, 2, 2);

    const double u = std::nextafter(1.0, 2.0);
    check("Crossing rounded to endpoint",
          {{{1, 0}, {2, 0}}, {{1, -1}, {u, 2}}}, 5, 4, 4, 1, 1);
    check("Distinct crossings with identical rounded XY",
          {base, {{1, -1}, {u, 2}}, {{1, -1}, {u, 3}}}, 7, 7, 7, 2, 1);

    run.run("Repeated pairs preserve matching contact IDs", [=]
    {
        const Segment2 s[]{base, {{6, 0}, {2, 0}}};
        const SegmentPair p[]{{0, 1}, {1, 0}, {0, 1}};
        const auto c = buildSegmentCuts(s, p);
        return c.size() == 4 && c[0].contact == c[3].contact &&
               c[1].contact == c[2].contact && c[0].contact != c[1].contact;
    });

    run.run("Opposite uses of a shared boundary", [=]
    {
        const auto g = buildArrangement(Lines{base, {{6, 0}, {2, 0}}});
        for (const auto& e : g.edges)
        {
            if (e.useCount != 2)
                continue;
            const auto a = g.uses.at(e.firstUse);
            const auto b = g.uses.at(e.firstUse + 1);
            return g.edges.size() == 3 && a.source == 0 && b.source == 1 &&
                   a.reversed != b.reversed;
        }
        return false;
    });

    const Lines square{base, {{4, 0}, {4, 4}},
                       {{4, 4}, {0, 4}}, {{0, 4}, {0, 0}}};

    run.run("Square and exterior", [&]
    {
        return areas(buildArrangement(square)) == std::vector<double>{-16, 16};
    });

    run.run("Intersecting rectangles preserve all boundary walks", [&]
    {
        auto s = square;
        s.insert(s.end(), {
            {{2, -1}, {6, -1}}, {{6, -1}, {6, 2}},
            {{6, 2}, {2, 2}}, {{2, 2}, {2, -1}}
        });

        const auto g = buildArrangement(s);
        return g.vertices.size() == 10 && g.edges.size() == 12 &&
               areas(g) == std::vector<double>{-24, 4, 8, 12};
    });

    run.run("Zero length without candidates", []
    {
        return rejectsLine({{1, 1}, {1, 1}});
    });

    run.run("Non-finite coordinate without candidates", []
    {
        return rejectsLine({{0, 0}, {1, std::numeric_limits<double>::infinity()}});
    });

    run.run("High-valence hub and degree-two chains share no walks", []
    {
        Lines s;
        for (int i = 0; i < 32; ++i)
        {
            const double x = i;
            s.push_back({{0, 0}, {1, x}});
            s.push_back({{1, x}, {2, 2 * x}});
        }
        s.push_back({{3, 0}, {4, 0}});
        const auto g = buildArrangement(s);
        return g.vertices.size() == 67 && g.edges.size() == 65 &&
               areas(g) == std::vector<double>{0, 0};
    });

    return run.finish();
}