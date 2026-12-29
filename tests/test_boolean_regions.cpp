#include "ImportTestSupport.hpp"
#include "slicing/BooleanRegions.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <utility>
#include <vector>

using namespace slicer;
using namespace slicer::slicing;

namespace
{
    using Op = BooleanOp;
    using Ring = std::vector<Point2>;
    using Group = std::vector<RegionSet>;

    Ring box(double x, double y, double w, double h)
    {
        return {{x, y}, {x+w, y}, {x+w, y+h}, {x, y+h}};
    }

    RegionSet region(std::vector<Ring> rings, double z = 1)
    {
        MeshSection s{{1}, z};
        for (const auto& ring : rings)
        {
            const auto base = s.segments.size();
            const auto point = [&](std::size_t i)
            {
                return SectionPoint{ring[i].x, ring[i].y, {base+i, base+i}};
            };

            for (std::size_t i = 0; i < ring.size(); ++i)
                s.segments.push_back({point(i), point((i+1) % ring.size()), base+i});
        }
        return classifyRegions(std::move(s));
    }

    bool verify(const BooleanOverlay& o, Op op, double expected)
    {
        const auto r = selectBoolean(o, op);
        if (!r.area || !tests::matchesScalar(*r.area, expected) ||
            (r.loops.empty() != (expected == 0)))
            return false;

        const auto& g = o.graph;
        std::vector<bool> used(g.next.size());
        for (const auto& loop : r.loops)
        {
            if (!loop.signedArea || loop.path.size() < 3)
                return false;

            std::vector<bool> seen(g.vertices.size());
            auto v = g.origin(loop.path.front());
            for (auto h : loop.path)
            {
                if (used.at(h) || g.origin(h) != v || seen.at(v))
                    return false;
                used[h] = seen[v] = true;
                v = g.origin(h ^ 1);
            }
            if (v != g.origin(loop.path.front()))
                return false;
        }

        const auto inside = [&](std::size_t h)
        {
            return (static_cast<unsigned>(op) & (1u << o.left[h])) != 0;
        };
        for (std::size_t h = 0; h < used.size(); ++h)
            if (used[h] != (inside(h) && !inside(h ^ 1)))
                return false;
        return true;
    }
}

int main()
{
    tests::TestRunner run;
    const auto a = region({box(0, 0, 10, 10)});
    const auto b = region({box(5, 0, 10, 10)});
    const auto edge = region({box(10, 0, 10, 10)});
    const auto corner = region({box(10, 10, 10, 10)});
    const auto plug = region({box(3, 3, 4, 4)});
    const auto island = box(4, 4, 2, 2);
    auto hole = box(3, 3, 4, 4);
    std::reverse(hole.begin(), hole.end());

    const auto check = [&](const char* name, Group x, Group y,
                           std::array<double, 5> expected)
    {
        run.run(name, [&]
        {
            const auto o = buildBooleanOverlay(x, y);
            return verify(o, Op::Union, expected[0]) &&
                   verify(o, Op::Intersection, expected[1]) &&
                   verify(o, Op::DifferenceAB, expected[2]) &&
                   verify(o, Op::DifferenceBA, expected[3]) &&
                   verify(o, Op::SymmetricDifference, expected[4]);
        });
    };

    check("Overlapping squares", {a}, {b}, {150, 50, 50, 50, 100});
    check("Identical squares", {a}, {a}, {100, 100, 0, 0, 0});
    check("Edge contact", {a}, {edge}, {200, 0, 100, 100, 200});
    check("Point contact", {a}, {corner}, {200, 0, 100, 100, 200});
    check("Disjoint squares", {a}, {region({box(20, 0, 1, 1)})},
          {101, 0, 100, 1, 101});
    check("Empty spans", {}, {}, {0, 0, 0, 0, 0});
    check("Empty section", {region({})}, {a}, {100, 0, 0, 100, 100});
    check("Contained domain", {a}, {plug}, {100, 16, 84, 0, 84});
    check("Island in a hole", {region({box(0, 0, 10, 10), hole})},
          {region({island})}, {88, 0, 84, 4, 88});
    check("Fill hole around nested island",
          {region({box(0, 0, 10, 10), hole, island})}, {plug},
          {100, 4, 84, 12, 96});
    check("Overlap within a group", {a, b}, {edge}, {200, 50, 100, 50, 150});
    check("Repeated material", {a, a}, {b, b}, {150, 50, 50, 50, 100});
    check("Rational crossing",
          {region({{{0, 0}, {2, 0}, {0, 2}}})},
          {region({{{0, 0}, {1, 0}, {0, 4}}})},
          {8.0/3, 4.0/3, 2.0/3, 2.0/3, 4.0/3});

    run.run("Point contact keeps two loops, edge contact removes the seam", [&]
    {
        const auto x = buildBooleanOverlay(Group{a}, Group{corner});
        const auto y = buildBooleanOverlay(Group{a}, Group{edge});
        return selectBoolean(x, Op::Union).loops.size() == 2 &&
               selectBoolean(y, Op::Union).loops.size() == 1;
    });

    run.run("Tangent hole keeps its winding", [&]
    {
        const auto d = region({{{0, 5}, {2, 3}, {4, 5}, {2, 7}}});
        const auto o = buildBooleanOverlay(Group{a}, Group{d});
        const auto r = selectBoolean(o, Op::DifferenceAB);
        return verify(o, Op::DifferenceAB, 92) && r.loops.size() == 2 &&
               *r.loops[0].signedArea * *r.loops[1].signedArea < 0;
    });

    run.run("Collapsed boundary keeps topology without a net area", []
    {
        const double u = std::nextafter(1.0, 2.0);
        const auto x = region({box(1, 0, 3, 4)});
        const auto y = region({{{1, -1}, {u, 2}, {0, 1}}});
        const auto o = buildBooleanOverlay(Group{x}, Group{y});
        const auto r = selectBoolean(o, Op::Intersection);
        return !o.graph.collapsed.empty() && !r.loops.empty() && !r.area;
    });

    run.run("Large translation exposes unreliable intersection coordinates", []
    {
        const auto measure = [](double x)
        {
            const auto t = region({box(x, 0, 4, 4)});
            const auto u = region({{{x-1, -2}, {x+3, -2}, {x-1, 3}}});
            const auto o = buildBooleanOverlay(Group{t}, Group{u});
            return selectBoolean(o, Op::Intersection).area;
        };
        const auto nearOrigin = measure(0);
        return nearOrigin && tests::matchesScalar(*nearOrigin, 1.225) &&
               !measure(std::ldexp(1.0, 52));
    });

    run.run("Different planes are rejected", [&]
    {
        const auto other = region({box(0, 0, 1, 1)}, 2);
        try { (void)buildBooleanOverlay(Group{a}, Group{other}); }
        catch (const std::invalid_argument&) { return true; }
        return false;
    });

    run.run("Invalid input is not an empty domain", [&]
    {
        try { (void)buildBooleanOverlay(Group{region({hole})}, {}); }
        catch (const std::invalid_argument&) { return true; }
        return false;
    });

    const auto frame = region({box(0, 0, 10, 10), hole});
    const auto freeSpace = [](Group parts, Group supports = {})
    {
        return classifyVoids(buildBooleanOverlay(parts, supports)).value();
    };

    run.run("Empty space and a solid have no bounded pocket", [&]
    {
        const auto empty = freeSpace({});
        const auto solid = freeSpace({a});
        return empty.pockets.empty() && empty.exterior.empty() &&
               solid.pockets.empty() && solid.exterior.size() == 1;
    });

    run.run("Subtract an island and ignore a separate solid", [&]
    {
        const auto v = freeSpace({frame, region({island}), corner});
        return v.exterior.size() == 2 && v.pockets.size() == 1 &&
               v.pockets[0].boundaries.size() == 2 &&
               v.pockets[0].area == 12;
    });

    run.run("A support may split a pocket or fill it completely", [&]
    {
        const auto bar = region({box(4.5, 3, 1, 4)});
        const auto v = freeSpace({frame}, {bar});
        return v.pockets.size() == 2 &&
               v.pockets[0].area == 6 && v.pockets[1].area == 6 &&
               freeSpace({frame}, {plug}).pockets.empty();
    });

    run.run("A corner contact does not create a passage", [&]
    {
        const auto south = region({box(0, -10, 10, 10)});
        const auto west = region({box(-10, 0, 10, 10)});
        const auto north = region({box(0, 10, 10, 10)});
        const auto v = freeSpace({south, west, north, edge});
        return v.pockets.size() == 1 && v.pockets[0].area == 100 &&
               freeSpace({south, west, north}).pockets.empty();
    });

    run.run("A tangent island stays in its own pocket", [&]
    {
        const auto d = region({{{3, 5}, {5, 4}, {6, 5}, {5, 6}}});
        const auto v = freeSpace({frame, d});
        return v.pockets.size() == 1 && v.pockets[0].area == 13 &&
               v.pockets[0].boundaries.size() == 2;
    });

    run.run("Each island belongs to the deepest enclosing pocket", [&]
    {
        auto outer = box(2, 2, 16, 16);
        auto inner = box(6, 6, 8, 8);
        std::reverse(outer.begin(), outer.end());
        std::reverse(inner.begin(), inner.end());
        const auto v = freeSpace({region({
            box(0, 0, 20, 20), outer, box(4, 4, 12, 12),
            inner, box(8, 8, 4, 4)
        })});
        if (v.pockets.size() != 2)
            return false;
        const auto x = v.pockets[0].area;
        const auto y = v.pockets[1].area;
        return (x == 112 && y == 48) || (x == 48 && y == 112);
    });

    run.run("An XY projection is not a single section", [&]
    {
        const Group upper{frame};
        const Group lower{plug};
        const auto map = projectRegionsXY({upper}, {lower});
        try { (void)classifyVoids(map); }
        catch (const std::invalid_argument&) { return true; }
        return false;
    });

    run.run("Unresolved free area is not an empty pocket list", [&]
    {
        const double e = std::ldexp(1.0, -49);
        const auto insert = region({box(3 + e, 3 + e, 4 - 2*e, 4 - 2*e)});
        return !classifyVoids(buildBooleanOverlay(Group{frame, insert}, {}));
    });

    run.run("Shuffled single-solid edges keep canonical graph IDs", [&]
    {
        auto s = region({box(0, 0, 10, 10), hole, island}).contours.section;
        std::swap(s.segments[0], s.segments[10]);
        std::swap(s.segments[2], s.segments[7]);
        std::swap(s.segments[1], s.segments[5]);
        std::vector<Segment2> lines;
        for (const auto& e : s.segments)
            lines.push_back({{e.from.x, e.from.y}, {e.to.x, e.to.y}});
        const Group group{classifyRegions(std::move(s))};
        const auto ref = buildArrangement(lines);
        const auto o = buildBooleanOverlay(group, {});
        const auto& g = o.graph;
        if (g.vertices != ref.vertices || g.next != ref.next || g.starts != ref.starts ||
            g.collapsed != ref.collapsed || g.edges.size() != ref.edges.size() ||
            g.uses.size() != ref.uses.size() || !verify(o, Op::Union, 88))
            return false;
        for (std::size_t i = 0; i < g.edges.size(); ++i)
        {
            const auto& x = g.edges[i];
            const auto& y = ref.edges[i];
            if (x.from != y.from || x.to != y.to || x.firstUse != y.firstUse ||
                x.useCount != y.useCount || g.uses[i].source != ref.uses[i].source ||
                g.uses[i].reversed != ref.uses[i].reversed)
                return false;
        }
        return true;
    });

    run.run("One nonempty support keeps the B mask and its material links", [&]
    {
        const Group empty{region({})};
        const Group solid{region({}), region({box(0, 0, 10, 10), hole, island})};
        const auto layer = buildBooleanOverlay(empty, solid);
        const auto xy = projectRegionsXY({empty}, {empty, solid});
        const auto light = projectRegionsXY({empty}, {empty, solid}, false);
        if (!verify(layer, Op::GroupA, 0) || !verify(layer, Op::GroupB, 88) ||
            layer.firstB || layer.z != 1 || xy.z || light.z || xy.left != layer.left ||
            xy.left != light.left || !xy.material.empty() || !light.lowerMaterial.empty() ||
            xy.lowerMaterial.size() != 24)
            return false;
        for (std::size_t h = 0; h < xy.left.size(); ++h)
        {
            const auto src = xy.graph.uses[xy.graph.edges[h / 2].firstUse].source;
            const std::size_t owner = src < 8 ? 0 : 8;
            if (xy.lowerMaterial[h] != (xy.left[h] ? owner : 12))
                return false;
        }
        return true;
    });

    run.run("Empty inputs on another plane still reject the overlay", [&]
    {
        try { (void)buildBooleanOverlay(Group{a}, Group{region({}, 2)}); }
        catch (const std::invalid_argument&) { return true; }
        return false;
    });

    run.run("Mixed signs of zero preserve the chosen endpoint", [&]
    {
        auto s = a.contours.section;
        s.segments[2].to.x = -0.0;
        const Group group{classifyRegions(std::move(s))};
        const auto o = buildBooleanOverlay(group, {});
        const auto ref = buildArrangement(std::vector<Segment2>{
            {{0, 0}, {10, 0}}, {{10, 0}, {10, 10}},
            {{10, 10}, {-0.0, 10}}, {{0, 10}, {0, 0}}
        });
        return verify(o, Op::Union, 100) && o.graph.vertices == ref.vertices &&
               std::signbit(o.graph.vertices.at(3).x) == std::signbit(ref.vertices.at(3).x);
    });

    return run.finish();
}