#include "ImportTestSupport.hpp"
#include "geometry/MeshPrimitives.hpp"
#include "slicing/SliceLayer.hpp"

#include <cmath>
#include <initializer_list>
#include <string_view>
#include <utility>

namespace
{
    using namespace slicer;
    using namespace slicer::scene;
    using namespace slicer::slicing;

    using tests::matchesScalar;
    using Kind = LayerContact::Kind;

    // Synthetic prisms isolate the Boolean stage
    // from support placement rules.
    SliceSolid box(
        SliceOrigin id,
        double x = 0,
        double y = 0,
        double z = 0,
        double height = 10,
        bool open = false
    )
    {
        const auto cube = geometry::makeCube(10);

        auto m = std::make_shared<geometry::Mesh>();

        for (const auto& p : cube.vertices())
        {
            m->addVertex({
                p.x + x,
                p.y + y,
                p.z < 0 ? z : z + height
            });
        }

        for (const auto& f : cube.faces())
        {
            const auto [a, b, c] = f.indices;

            if (!open || m->faceCount() < 11)
                m->addFace(a, b, c);
        }

        return {
            id,
            m,
            geometry::boundingBox(*m).value()
        };
    }

    auto sample(std::vector<SliceSolid> solids)
    {
        auto bounds = solids.at(0).bounds;

        for (const auto& s : solids)
        {
            bounds.include(s.bounds.minimum);
            bounds.include(s.bounds.maximum);
        }

        return std::make_shared<SliceScene>(SliceScene{
            17,
            PrintVolume({100, 100, 50}),
            std::move(solids),
            bounds,
            LayerPlan(bounds.maximum.z, 1),
            {}
        });
    }

    geometry::Mesh bridge()
    {
        geometry::Mesh m;

        const double x[] = {
            -20, -12, -12, 12, 12, 20, 20, -20
        };

        const double z[] = {
            0, 0, 14, 14, 0, 0, 20, 20
        };

        for (double y : {-10.0, 10.0})
        {
            for (std::size_t i = 0; i < 8; ++i)
                m.addVertex({x[i], y, z[i]});
        }

        const std::size_t cap[][3] = {
            {0, 1, 2},
            {0, 2, 7},
            {7, 2, 3},
            {7, 3, 6},
            {3, 4, 5},
            {3, 5, 6}
        };

        for (const auto& [a, b, c] : cap)
        {
            m.addFace(a, b, c);
            m.addFace(8 + a, 8 + c, 8 + b);
        }

        for (std::size_t i = 0; i < 8; ++i)
        {
            const auto j = (i + 1) % 8;

            m.addFace(j, i, i + 8);
            m.addFace(j, i + 8, j + 8);
        }

        return m;
    }

    const SupportProfile profile{
        2, 1, 0.5,
        1, 2, 2, 1,
        8
    };
}

int main()
{
    tests::TestRunner run;

    run.run("Each group is a union before measuring overlap", []
    {
        const auto layer = sliceLayer(sample({
            box({1}),
            box({1, 7}, 5),
            box({2}, 5),
            box({2, 7}, 10)
        }), 0);

        const auto a = layer.areas().value();

        const auto& g = layer.geometry.value();

        const auto id = g.overlay.firstB;

        const auto next = id +
            layer.supports.at(0).contours.section.segments.size();

        return a.parts == 150 &&
               a.supports == 150 &&
               a.overlap == 100 &&
               a.total == 200 &&
               g.contacts.empty() &&
               layer.source(id).origin == SliceOrigin{1, 7} &&
               layer.source(next).origin == SliceOrigin{2, 7} &&
               layer.source(id).face ==
                   layer.supports[0].contours.section.segments[0].face;
    });

    run.run("Coincident solids occupy the same material once", []
    {
        const auto layer = sliceLayer(sample({
            box({3}),
            box({3, 1})
        }), 0);

        const auto a = layer.areas().value();

        return a.total == 100 &&
               a.overlap == 100 &&
               layer.geometry->contacts.empty();
    });

    run.run("One touching corner and a separate support", []
    {
        const auto layer = sliceLayer(sample({
            box({1}),
            box({1, 2}, 10, 10),
            box({1, 3}, -20)
        }), 0);

        const auto& g = layer.geometry.value();

        return layer.areas().value().total == 300 &&
               g.overlap.area == 0 &&
               g.contacts.size() == 1 &&
               g.contacts[0].kind == Kind::Point;
    });

    run.run("A remote overlap does not hide an isolated touch", []
    {
        const auto layer = sliceLayer(sample({
            box({1}),
            box({1, 4}, 5),
            box({1, 5}, -10, 10)
        }), 0);

        const auto& g = layer.geometry.value();

        return g.overlap.area == 50 &&
               g.total.area == 250 &&
               g.contacts.size() == 1 &&
               g.contacts[0].kind == Kind::Point;
    });

    run.run("Shared fragments have no duplicate point reports", []
    {
        const auto layer = sliceLayer(sample({
            box({1}),
            box({1, 3}, 10)
        }), 0);

        const auto& g = layer.geometry.value();

        double length = 0;

        for (const auto& c : g.contacts)
        {
            if (c.kind != Kind::Edge)
                return false;

            const auto& graph = g.overlay.graph;

            const auto& e = graph.edges.at(c.halfEdge / 2);

            length += std::abs(
                graph.vertices[e.from].y -
                graph.vertices[e.to].y
            );
        }

        return length == 10 &&
               g.overlap.area == 0 &&
               g.total.area == 200;
    });

    run.run("Empty sections retain their origin and the actual last interval", []
    {
        const auto s = sample({
            box({1}, 0, 0, 1, 1.2),
            box({2, 6}, 20, 0, 0, 0.5)
        });

        const auto first = sliceLayer(s, 0);
        const auto last = sliceLayer(s, 2);

        return first.areas().value().total == 0 &&
               first.parts.size() == 1 &&
               last.scene->revision == 17 &&
               last.interval.plane == 2.1 &&
               matchesScalar(last.interval.thickness(), 0.2) &&
               last.areas().value().total == 100 &&
               last.supports.at(0).area == 0;
    });

    run.run("Empty sources do not shift face provenance", []
    {
        const auto layer = sliceLayer(sample({
            box({1}, 0, 0, 2),
            box({1, 6}),
            box({1, 7}, 20, 0, 2)
        }), 0);

        if (layer.source(0).origin != SliceOrigin{1, 6})
            return false;

        const auto n = layer.geometry.value().overlay.graph.starts.size();

        try
        {
            (void)layer.source(n);
            return false;
        }
        catch (const std::out_of_range&)
        {
            return true;
        }
    });

    run.run("An open support cannot disappear from the total", []
    {
        const auto layer = sliceLayer(sample({
            box({1, 5}, 0, 0, 0, 10, true),
            box({1})
        }), 0);

        const auto& c = layer.supports.at(0).contours;

        return !layer.geometry &&
               !layer.areas() &&
               !c.clean() &&
               c.section.origin == SliceOrigin{1, 5} &&
               layer.parts.at(0).area == 100;
    });

    run.run("Inspection data remains visible without final areas", []
    {
        const auto s = sample({box({1})});

        s->diagnostics.push_back({
            SliceIssue::CrossPartSupportChecksPending,
            SliceOrigin{1}
        });

        const auto layer = sliceLayer(s, 0);

        return !layer.areas() &&
               layer.geometry.value().total.area == 100 &&
               layer.scene->diagnostics.size() == 1;
    });

    run.run("Reject invalid scenes and out-of-range indices", []
    {
        try
        {
            (void)sliceLayer(nullptr, 0);
            return false;
        }
        catch (const std::invalid_argument&)
        {
        }

        const auto s = sample({box({1})});

        try
        {
            (void)sliceLayer(s, 10);
            return false;
        }
        catch (const std::out_of_range&)
        {
        }

        s->bounds.reset();

        try
        {
            (void)sliceLayer(s, 0);
            return false;
        }
        catch (const std::invalid_argument&)
        {
            return true;
        }
    });

    SceneState state;

    state.applyPrintVolume({80, 80, 80});

    run.run("A spatial support crosses the same plane twice", [&]
    {
        const auto mesh = geometry::makeCube(10);

        ObjectState part(
            mesh,
            geometry::boundingBox(mesh).value()
        );

        auto pose = part.transform().pose();

        pose.translation.z = 5;

        part.setPose(pose);

        const auto hit = SupportAnchor::pick(
            part,
            {{0, 0, 22}, {0, 0, -1}, 30}
        ).value();

        auto route = profile;

        route.spatial = true;
        route.bends = {{10, 0, 15}};

        SupportCollection supports;

        if (!supports.insert(
                Support(hit, FixedBase{10, 0}, route),
                part,
                state
            ))
        {
            return false;
        }

        const SlicePart input[] = {
            {7, part, supports}
        };

        const auto layer = sliceLayer(
            captureSliceScene(input, state, 1, 18),
            13
        );

        const auto a = layer.areas().value();

        return layer.supports.size() == 1 &&
               layer.supports[0].boundaries.size() == 2 &&
               layer.geometry->supports.loops.size() == 2 &&
               a.parts == 0 &&
               matchesScalar(a.total, 4 * std::sqrt(2.0)) &&
               a.total == a.supports;
    });

    run.run("Bridge with and without its central support", [&]
    {
        const auto mesh = bridge();

        ObjectState part(
            mesh,
            geometry::boundingBox(mesh).value()
        );

        SupportCollection supports;

        const SlicePart input[] = {
            {9, part, supports}
        };

        const auto bare = captureSliceScene(
            input,
            state,
            1,
            19
        );

        const auto hit = SupportAnchor::pick(
            part,
            {{0, 0, 0}, {0, 0, 1}, 30}
        ).value();

        if (!supports.insert(
                Support(hit, ProjectedBase{}, profile),
                part,
                state
            ))
        {
            return false;
        }

        const auto full = captureSliceScene(
            input,
            state,
            1,
            20
        );

        if (bare->plan.size() != 20 ||
            full->plan.size() != 20 ||
            full->solids.at(1).bounds.maximum.z != 14)
        {
            return false;
        }

        double volume = 0;

        for (std::size_t i = 0; i < 20; ++i)
        {
            const auto plain = sliceLayer(bare, i);

            const auto layer = sliceLayer(full, i);

            const auto a = layer.areas().value();

            const double expected = i < 14 ? 320 : 800;

            if (plain.areas().value().total != expected ||
                a.parts != expected ||
                plain.geometry->parts.loops.size() !=
                    (i < 14 ? 2u : 1u) ||
                a.overlap != 0 ||
                (a.supports > 0) != (i < 14) ||
                !matchesScalar(a.total, expected + a.supports))
            {
                return false;
            }

            volume += a.parts * layer.interval.thickness();
        }

        const auto plain = compareLayers(
            sliceLayer(bare, 13),
            sliceLayer(bare, 14)
        );

        const auto supported = compareLayers(
            sliceLayer(full, 13),
            sliceLayer(full, 14)
        );

        using Coverage = LayerTransition::Coverage;

        if (plain.coverage() != Coverage::Partial ||
            supported.coverage() != Coverage::Partial ||
            plain.regions.size() != 1 ||
            supported.regions.size() != 1 ||
            plain.regions[0].coverage() != Coverage::Partial ||
            supported.regions[0].coverage() != Coverage::Partial ||
            plain.covered.area != 320 ||
            plain.exposed.area != 480 ||
            !matchesScalar(
                supported.exposed.area.value(),
                480 - std::sqrt(0.5)
            ))
        {
            return false;
        }

        const auto metrics = std::get<StackMetrics>(
            measureStack(full, StackMode::WithSupport)
        );

        const auto& graph = metrics.support.value();
        const auto& top = graph.nodes.at(graph.offsets.at(14));
        if (!top.grounded() || top.parentCount != 3)
            return false;

        // Octagonal sections: A = 2 sqrt(2) r^2,
        // sampled every millimeter.
        const double added = 2 * std::sqrt(2.0) * (
            4 +
            1.75 * 1.75 +
            1.25 * 1.25 +
            8 +
            0.875 * 0.875 +
            0.625 * 0.625 +
            0.25
        );

        return volume == 9280 &&
               metrics.partsMm3 == volume &&
               metrics.overlapMm3 == 0 &&
               matchesScalar(metrics.supportsMm3, added) &&
               matchesScalar(metrics.addedMm3, added) &&
               matchesScalar(
                   metrics.totalMl(),
                   (volume + added) / 1000
               ) &&
               matchesScalar(
                   supported.covered.area.value() - plain.covered.area.value(),
                   std::sqrt(0.5)
               );
    });

    run.run("A partial last layer contributes its actual thickness", []
    {
        const auto s = sample({
            box({1}, 0, 0, 0, 2.2)
        });

        const auto m = std::get<StackMetrics>(
            measureStack(s)
        );

        return m.revision == 17 &&
               m.layers.size() == 3 &&
               m.plan.size() == 3 &&
               m.layers.at(2).total == 100 &&
               matchesScalar(m.plan.at(2).thickness(), 0.2) &&
               matchesScalar(m.totalMm3, 220) &&
               matchesScalar(m.totalMl(), 0.22);
    });

    run.run("Empty layers count towards bed height only", []
    {
        const auto s = sample({
            box({1}, 0, 0, 3)
        });

        const auto m = std::get<StackMetrics>(
            measureStack(s)
        );

        return m.plan.top() == 13 &&
               m.layers.size() == 13 &&
               m.layers.at(2).total == 0 &&
               m.layers.at(3).total == 100 &&
               m.sampledHeightMm == 10 &&
               m.totalMl() == 1;
    });

    run.run("Net support volume excludes shared material", []
    {
        const auto s = sample({
            box({1}),
            box({1, 7}, 5),
            box({2}, 5),
            box({2, 7}, 10)
        });

        const auto m = std::get<StackMetrics>(
            measureStack(s)
        );

        return m.partsMm3 == 1500 &&
               m.supportsMm3 == 1500 &&
               m.overlapMm3 == 1000 &&
               m.totalMm3 == 2000 &&
               m.addedMm3 == m.totalMm3 - m.partsMm3 &&
               m.addedMl() == 0.5;
    });

    run.run("Coincident material adds no resin", []
    {
        const auto s = sample({
            box({1}),
            box({1, 2})
        });

        const auto m = std::get<StackMetrics>(
            measureStack(s)
        );

        return m.supportsMm3 == 1000 &&
               m.overlapMm3 == 1000 &&
               m.addedMm3 == 0 &&
               m.totalMm3 == 1000;
    });

    run.run("A late section failure discards partial volumes", []
    {
        const auto s = sample({
            box({1}),
            box({1, 2}, 20, 0, 3, 5, true)
        });

        const auto f = std::get<StackFailure>(
            measureStack(s)
        );

        return f.reason == StackFailure::Reason::InvalidSection &&
               f.layer == 3;
    });

    run.run("Missing and inspection-only scenes have no estimates", []
    {
        const auto s = sample({box({1})});

        s->diagnostics.push_back({
            SliceIssue::OpenBoundary,
            SliceOrigin{1}
        });

        const auto a = std::get<StackFailure>(
            measureStack(nullptr)
        );

        const auto b = std::get<StackFailure>(
            measureStack(s)
        );

        return a.reason == StackFailure::Reason::InvalidScene &&
               !a.layer &&
               b.reason == StackFailure::Reason::InspectionOnly &&
               !b.layer;
    });

    run.run("Volume overflow identifies the offending layer", []
    {
        const auto s = sample({
            box({1}, 0, 0, 0, 1e307)
        });

        s->plan = LayerPlan(1e307, 1e307);

        const auto f = std::get<StackFailure>(
            measureStack(s)
        );

        return f.reason == StackFailure::Reason::NumericRange &&
               f.layer == 0;
    });

    run.run("Halving the step quarters the pyramid volume error", [&]
    {
        geometry::Mesh mesh;

        mesh.addVertex({-5, -5, 0});
        mesh.addVertex({ 5, -5, 0});
        mesh.addVertex({ 5,  5, 0});
        mesh.addVertex({-5,  5, 0});
        mesh.addVertex({ 0,  0, 10});

        mesh.addFace(0, 2, 1);
        mesh.addFace(0, 3, 2);

        for (std::size_t i = 0; i < 4; ++i)
            mesh.addFace(i, (i + 1) % 4, 4);

        ObjectState part(
            mesh,
            geometry::boundingBox(mesh).value()
        );

        SupportCollection supports;

        const SlicePart input[] = {
            {1, part, supports}
        };

        const auto volume = [&](double step)
        {
            const auto s = captureSliceScene(
                input,
                state,
                step,
                21
            );

            return std::get<StackMetrics>(
                measureStack(s)
            ).totalMm3;
        };

        const double exact = 1000.0 / 3.0;

        const double coarse = volume(1.0);

        const double fine = volume(0.5);

        return matchesScalar(coarse, 332.5) &&
               matchesScalar(fine, 333.125) &&
               matchesScalar(
                   exact - coarse,
                   4 * (exact - fine)
               );
    });

    using Coverage = LayerTransition::Coverage;

    run.run("Consecutive solid sections retain their height and coverage", []
    {
        const auto s = sample({box({1})});

        const auto lower = sliceLayer(s, 0);
        const auto upper = sliceLayer(s, 1);

        const auto t = compareLayers(lower, upper);

        return t.coverage() == Coverage::Full &&
               t.covered.area == 100 &&
               t.exposed.area == 0 &&
               !t.overlay.z &&
               t.contacts.empty() &&
               t.revision == 17 &&
               t.upperIndex == 1 &&
               lower.parts.at(0).contours.section.z == 0.5 &&
               upper.parts.at(0).contours.section.z == 1.5;
    });

    run.run("An empty sample differs from material above empty space", []
    {
        const auto s = sample({
            box({1}, 0, 0, 2)
        });

        const auto gap = sliceLayer(s, 1);

        const auto a = compareLayers(
            sliceLayer(s, 0),
            gap
        );

        const auto b = compareLayers(
            gap,
            sliceLayer(s, 2)
        );

        return a.coverage() == Coverage::Empty &&
               b.coverage() == Coverage::NoOverlap &&
               b.exposed.area == 100 &&
               b.contacts.empty();
    });

    run.run("A separate new component can coexist with a covered one", []
    {
        const auto s = sample({
            box({1}),
            box({2}, 20, 0, 1)
        });

        const auto t = compareLayers(
            sliceLayer(s, 0),
            sliceLayer(s, 1)
        );

        return t.coverage() == Coverage::Partial &&
               t.covered.area == 100 &&
               t.exposed.area == 100 &&
               t.exposed.loops.size() == 1;
    });

    run.run("Projected point and edge contacts contribute zero area", []
    {
        const auto check = [](double y, Kind kind)
        {
            const auto s = sample({
                box({1}, 0, 0, 0, 1),
                box({2}, 10, y, 1)
            });

            const auto t = compareLayers(
                sliceLayer(s, 0),
                sliceLayer(s, 1)
            );

            if (t.coverage() != Coverage::NoOverlap ||
                t.contacts.empty())
            {
                return false;
            }

            for (const auto& c : t.contacts)
            {
                if (c.kind != kind)
                    return false;
            }

            return t.covered.area == 0 &&
                   t.exposed.area == 100;
        };

        return check(10, Kind::Point) &&
               check(0, Kind::Edge);
    });

    run.run("A real hole in the lower layer provides no coverage", []
    {
        std::vector<SliceSolid> solids;

        PartId id = 1;

        for (int x = -1; x <= 1; ++x)
        {
            for (int y = -1; y <= 1; ++y)
            {
                if (x || y)
                {
                    solids.push_back(
                        box({id++}, 10 * x, 10 * y, 0, 1)
                    );
                }
            }
        }

        solids.push_back(box({id}, 0, 0, 1));

        const auto s = sample(std::move(solids));

        const auto lower = sliceLayer(s, 0);

        const auto t = compareLayers(
            lower,
            sliceLayer(s, 1)
        );

        return lower.areas().value().total == 800 &&
               lower.geometry->total.loops.size() == 2 &&
               t.coverage() == Coverage::NoOverlap &&
               t.exposed.area == 100;
    });

    run.run("Overlapping lower sources cover upper supports only once", []
    {
        const auto s = sample({
            box({1}, 0, 0, 0, 1),
            box({1, 1}, 0, 0, 0, 1),
            box({1, 2}, 5, 0, 1)
        });

        const auto t = compareLayers(
            sliceLayer(s, 0),
            sliceLayer(s, 1)
        );

        return t.coverage() == Coverage::Partial &&
               t.covered.area == 50 &&
               t.exposed.area == 50;
    });

    run.run("Section failures are not reported as empty layers", []
    {
        const auto s = sample({
            box({1}),
            box({1, 2}, 20, 0, 1, 3, true)
        });

        const auto t = compareLayers(
            sliceLayer(s, 0),
            sliceLayer(s, 1)
        );

        return t.coverage() == Coverage::Unresolved &&
               t.regions.empty() &&
               !t.covered.area &&
               !t.exposed.area;
    });

    run.run("Reject reversed, skipped and unrelated layer pairs", []
    {
        const auto s = sample({box({1})});

        const auto a = sliceLayer(s, 0);
        const auto b = sliceLayer(s, 1);

        const auto rejects = [](
            const SliceLayer& lo,
            const SliceLayer& hi
        )
        {
            try
            {
                (void)compareLayers(lo, hi);
            }
            catch (const std::invalid_argument&)
            {
                return true;
            }

            return false;
        };

        return rejects(b, a) &&
               rejects(a, a) &&
               rejects(a, sliceLayer(s, 2)) &&
               rejects(a, sliceLayer(sample({box({1})}), 1));
    });

    run.run("Projection rejects different heights inside one group", []
    {
        const auto s = sample({box({1})});

        const auto a = sliceLayer(s, 0);
        const auto b = sliceLayer(s, 1);

        try
        {
            (void)projectRegionsXY(
                {a.parts, b.parts},
                {}
            );
        }
        catch (const std::invalid_argument&)
        {
            return true;
        }

        return false;
    });

    run.run("An overhang and a separate island can have identical totals", []
    {
        const auto check = [](
            double x,
            std::size_t expected
        )
        {
            const auto s = sample({
                box({1}),
                box({2}, x, 0, 1)
            });

            const auto upper = sliceLayer(s, 1);

            const auto t = compareLayers(
                sliceLayer(s, 0),
                upper
            );

            if (t.covered.area != 100 ||
                t.exposed.area != 100 ||
                t.regions.size() != expected)
            {
                return false;
            }

            if (expected == 1)
            {
                return t.regions[0].coverage() ==
                       Coverage::Partial;
            }

            std::size_t islands = 0;

            for (const auto& r : t.regions)
            {
                if (r.isIsland())
                {
                    ++islands;

                    if (upper.source(r.source).origin !=
                        SliceOrigin{2})
                    {
                        return false;
                    }
                }
            }

            return islands == 1;
        };

        return check(10, 1) && check(20, 2);
    });

    run.run("A corner cannot transfer support between upper components", []
    {
        const auto s = sample({
            box({1}),
            box({2}, 10, 10, 1)
        });

        const auto t = compareLayers(
            sliceLayer(s, 0),
            sliceLayer(s, 1)
        );

        return t.regions.size() == 2 &&
               t.regions[0].isIsland() !=
               t.regions[1].isIsland();
    });

    run.run("Overlapping upper solids form one material region", []
    {
        const auto s = sample({
            box({1}),
            box({1, 7}, 5, 0, 1)
        });

        const auto t = compareLayers(
            sliceLayer(s, 0),
            sliceLayer(s, 1)
        );

        return t.regions.size() == 1 &&
               t.regions[0].coverage() == Coverage::Partial &&
               t.exposed.area == 50;
    });

    run.run("A new support can itself be an island", []
    {
        const auto s = sample({
            box({1}),
            box({1, 9}, 18, 0, 1)
        });

        const auto upper = sliceLayer(s, 1);

        const auto t = compareLayers(
            sliceLayer(s, 0),
            upper
        );

        for (const auto& r : t.regions)
        {
            if (r.isIsland())
            {
                return upper.source(r.source).origin ==
                       SliceOrigin{1, 9};
            }
        }

        return false;
    });

    run.run("An enclosed support tip reaches the surrounding material", [&]
    {
        const auto mesh = geometry::makeCube(10);

        ObjectState part(
            mesh,
            geometry::boundingBox(mesh).value()
        );

        auto pose = part.transform().pose();

        pose.translation.z = 19;

        part.setPose(pose);

        const auto hit = SupportAnchor::pick(
            part,
            {{0, 0, 0}, {0, 0, 1}, 30}
        ).value();

        SupportCollection supports;

        if (!supports.insert(
                Support(hit, ProjectedBase{}, profile),
                part,
                state
            ))
        {
            return false;
        }

        const SlicePart input[] = {
            {7, part, supports}
        };

        const auto s = captureSliceScene(
            input,
            state,
            1,
            30
        );

        const auto t = compareLayers(
            sliceLayer(s, 13),
            sliceLayer(s, 14)
        );

        const auto metrics = std::get<StackMetrics>(
            measureStack(s, StackMode::WithSupport)
        );
        const auto& g = metrics.support.value();
        const auto& node = g.nodes.at(g.offsets.at(14));
        const auto parent = g.parents.at(node.firstParent);

        return node.state == SupportGraph::State::Connected &&
               node.parentCount == 1 &&
               sliceLayer(s, 13).source(g.nodes.at(parent).source).origin.support &&
               t.regions.size() == 1 &&
               t.regions[0].coverage() == Coverage::Partial &&
               t.regions[0].coveredLoops.size() == 1 &&
               t.regions[0].exposedLoops.size() == 2 &&
               matchesScalar(
                   t.covered.area.value(),
                   std::sqrt(0.5)
               );
    });

    run.run("A hollow cube and its central island share one mesh", [&]
    {
        auto mesh = geometry::makeCube(10);

        for (double side : {6.0, 2.0})
        {
            const auto inner = geometry::makeCube(side);

            const auto base = mesh.vertexCount();

            for (const auto& p : inner.vertices())
                mesh.addVertex(p);

            for (const auto& [v] : inner.faces())
            {
                if (side == 6)
                {
                    mesh.addFace(
                        base + v[0],
                        base + v[2],
                        base + v[1]
                    );
                }
                else
                {
                    mesh.addFace(
                        base + v[0],
                        base + v[1],
                        base + v[2]
                    );
                }
            }
        }

        ObjectState part(
            mesh,
            geometry::boundingBox(mesh).value()
        );

        auto pose = part.transform().pose();

        pose.translation.z = 5;

        part.setPose(pose);

        SupportCollection supports;

        const SlicePart input[] = {
            {8, part, supports}
        };

        const auto s = captureSliceScene(
            input,
            state,
            1,
            31
        );

        const auto current = sliceLayer(s, 4);

        const auto t = compareLayers(
            sliceLayer(s, 3),
            current
        );

        using State = SupportGraph::State;
        const auto m = std::get<StackMetrics>(
            measureStack(s, StackMode::WithDiagnostics)
        );
        const auto& cavities = m.voids.value().regions;
        if (cavities.size() != 1 || !cavities[0].closed() ||
            cavities[0].firstLayer != 2 || cavities[0].lastLayer != 7 ||
            cavities[0].volumeMm3 != 208)
            return false;
        const auto& g = m.support.value();
        std::size_t island = g.nodes.size();
        std::size_t floating = g.nodes.size();

        for (auto j = g.offsets.at(4); j < g.offsets.at(6); ++j)
        {
            const auto& n = g.nodes[j];
            if (n.state == State::Island)
                island = j;
            if (n.state == State::Floating)
                floating = j;
        }

        const auto v = classifyVoids(current.geometry->overlay).value();
        if (v.pockets.size() != 1 ||
            v.pockets[0].area != 32 ||
            v.pockets[0].boundaries.size() != 2 ||
            m.totalMm3 != 792 ||
            island >= g.offsets.at(5) ||
            floating < g.offsets.at(5) ||
            floating >= g.offsets.at(6) ||
            g.nodes[floating].parentCount != 1 ||
            g.parents.at(g.nodes[floating].firstParent) != island ||
            current.source(g.nodes[island].source).face < 24 ||
            t.regions.size() != 2 ||
            t.covered.area != 64 ||
            t.exposed.area != 4)
        {
            return false;
        }

        for (const auto& r : t.regions)
        {
            if (r.isIsland())
            {
                return r.exposedLoops.size() == 1 &&
                       current.source(r.source).face >= 24 &&
                       t.exposed.loops.at(
                           r.exposedLoops[0]
                       ).signedArea == 4;
            }
        }

        return false;
    });

    using State = SupportGraph::State;
    const auto trace = [](std::vector<SliceSolid> solids)
    {
        return std::get<StackMetrics>(
            measureStack(sample(std::move(solids)), StackMode::WithSupport)
        ).support.value();
    };

    run.run("Tracing preserves volumes and the partial last interval", []
    {
        const auto s = sample({box({1}, 0, 0, 0, 2.2)});
        const auto a = std::get<StackMetrics>(measureStack(s));
        const auto b = std::get<StackMetrics>(
            measureStack(s, StackMode::WithSupport)
        );
        const auto& g = b.support.value();

        return !a.support && !a.unresolvedSupport && !b.unresolvedSupport &&
               a.totalMm3 == b.totalMm3 && matchesScalar(b.totalMm3, 220) &&
               g.offsets == std::vector<std::size_t>{0, 1, 2, 3} &&
               g.parents == std::vector<std::size_t>{0, 1} &&
               g.nodes.at(0).state == State::Bed &&
               g.nodes.at(2).state == State::Connected;
    });

    run.run("The first sample alone cannot prove bed contact", [&]
    {
        const auto g = trace({box({1}), box({2}, 20, 0, 0.2, 2)});
        const auto a = g.nodes.at(0).state;
        const auto b = g.nodes.at(1).state;

        return g.offsets.at(1) == 2 &&
               ((a == State::Bed && b == State::Island) ||
                (b == State::Bed && a == State::Island));
    });

    run.run("No support path can jump across an empty sample", [&]
    {
        const auto g = trace({box({1}, 0, 0, 0, 1), box({2}, 0, 0, 2, 2)});

        return g.offsets == std::vector<std::size_t>{0, 1, 1, 2, 3} &&
               g.parents == std::vector<std::size_t>{1} &&
               g.nodes.at(1).state == State::Island &&
               g.nodes.at(2).state == State::Floating;
    });

    run.run("Point and edge contacts supply no parent", [&]
    {
        for (double y : {0.0, 10.0})
        {
            const auto g = trace({box({1}, 0, 0, 0, 1), box({2}, 10, y, 1, 1)});
            if (!g.parents.empty() || g.nodes.at(1).state != State::Island)
                return false;
        }
        return true;
    });

    run.run("A merge and split preserve the original island", [&]
    {
        const auto g = trace({
            box({1}, -10, 0, 0, 4),
            box({2}, 10, 0, 1, 3),
            box({3}, 0, 0, 2, 1)
        });
        const auto& joint = g.nodes.at(3);
        const auto a = g.parents.at(joint.firstParent);
        const auto b = g.parents.at(joint.firstParent + 1);

        return g.offsets == std::vector<std::size_t>{0, 1, 3, 4, 6} &&
               joint.parentCount == 2 && joint.grounded() &&
               g.nodes.at(a).grounded() != g.nodes.at(b).grounded() &&
               (g.nodes.at(a).state == State::Island ||
                g.nodes.at(b).state == State::Island) &&
               g.nodes.at(4).grounded() && g.nodes.at(5).grounded() &&
               g.parents.at(g.nodes.at(4).firstParent) == 3 &&
               g.parents.at(g.nodes.at(5).firstParent) == 3;
    });

    run.run("Two overlap patches yield just one parent", [&]
    {
        // Two opposing U shapes share the tips of both arms.
        const auto g = trace({
            box({1}, -10, 0, 0, 2), box({2}, 10, 0, 0, 2),
            box({3}, -10, -10, 0, 1), box({4}, 0, -10, 0, 1),
            box({5}, 10, -10, 0, 1), box({6}, -10, 10, 1, 1),
            box({7}, 0, 10, 1, 1), box({8}, 10, 10, 1, 1)
        });

        return g.nodes.size() == 2 && g.nodes[1].grounded() &&
               g.parents == std::vector<std::size_t>{0};
    });

    run.run("An unresolved bed section preserves valid sample metrics", []
    {
        // Synthetic open wall visible only at the bed.
        auto wall = std::make_shared<geometry::Mesh>();
        wall->addVertex({20, 0, 0});
        wall->addVertex({25, 0, 0});
        wall->addVertex({25, 0, 0.2});
        wall->addFace(0, 1, 2);
        const auto s = sample({
            box({1}), {{2}, wall, geometry::boundingBox(*wall).value()}
        });
        const auto m = std::get<StackMetrics>(
            measureStack(s, StackMode::WithDiagnostics)
        );

        return m.voids && m.voids->regions.empty() && !m.unresolvedVoids &&
               !m.support && m.unresolvedSupport == 0 && m.totalMm3 == 1000;
    });

    // Each row is a layer, from bottom to top. Cells are 10 x 10 x 1 mm.
    // Solid rails at y = +/-10 leave the row ends open to the exterior.
    const auto chambers = [](std::initializer_list<std::string_view> rows)
    {
        std::vector<SliceSolid> solids;
        double z = 0;
        PartId id = 0;
        for (const auto row : rows)
        {
            double x = 5 - 5 * static_cast<double>(row.size());
            for (char c : row)
            {
                for (double y : {-10.0, 10.0})
                    solids.push_back(box({++id}, x, y, z, 1));
                if (c == '#')
                    solids.push_back(box({++id}, x, 0, z, 1));
                if (c == 'S')
                    solids.push_back(box({id, 1}, x, 0, z, 1));
                x += 10;
            }
            ++z;
        }
        return sample(std::move(solids));
    };

    const auto analyze = [&](std::initializer_list<std::string_view> rows)
    {
        return std::get<StackMetrics>(
            measureStack(chambers(rows), StackMode::WithVoids)
        ).voids.value();
    };

    run.run("An unknown bed opening keeps material volume available", [&]
    {
        auto s = chambers({"#.#", "#.#"});
        auto wall = std::make_shared<geometry::Mesh>();
        wall->addVertex({0, 0, 0});
        wall->addVertex({1, 0, 0});
        wall->addVertex({1, 0, 0.2});
        wall->addFace(0, 1, 2);
        s->solids.push_back({{100}, wall, geometry::boundingBox(*wall).value()});
        const auto m = std::get<StackMetrics>(measureStack(s, StackMode::WithVoids));
        return !m.voids && m.unresolvedVoids == 0 && m.totalMm3 == 1600;
    });

    run.run("Through hole reaches both ends", [&]
    {
        const auto v = analyze({"#.#", "#.#"});
        const auto& r = v.regions.at(0);
        return v.regions.size() == 1 && r.bed && r.top && !r.side &&
               !r.closed() && r.volumeMm3 == 200;
    });

    run.run("A bed opening is distinct from a top opening", [&]
    {
        const auto a = analyze({"#.#", "###"});
        const auto b = analyze({"###", "#.#"});
        const auto& x = a.regions.at(0);
        const auto& y = b.regions.at(0);
        return x.bed && !x.top && !x.side &&
               y.top && !y.bed && !y.side;
    });

    run.run("A later side exit also vents previous sections", [&]
    {
        const auto v = analyze({"###", "#.#", "#.#", "..#", "###"});
        const auto& r = v.regions.at(0);
        return v.regions.size() == 1 && r.side && !r.bed && !r.top &&
               r.firstLayer == 1 && r.lastLayer == 2 && r.volumeMm3 == 200;
    });

    run.run("An edge alone does not connect two pockets", [&]
    {
        const auto v = analyze({"####", "#.##", "##.#", "####"});
        return v.regions.size() == 2 && v.regions[0].closed() &&
               v.regions[1].closed() && v.component.at(0) != v.component.at(1);
    });

    run.run("Merged and split channels count each pocket once", [&]
    {
        const auto v = analyze({"#####", "#.#.#", "#...#", "#.#.#", "#####"});
        return v.offsets == std::vector<std::size_t>{0, 0, 2, 3, 5, 5} &&
               v.component == std::vector<std::size_t>{0, 0, 0, 0, 0} &&
               v.regions.size() == 1 && v.regions[0].closed() &&
               v.regions[0].volumeMm3 == 700;
    });

    run.run("A support can seal just one channel", [&]
    {
        const auto v = analyze({"#####", "#.#.#", "#S#.#"});
        if (v.regions.size() != 2)
            return false;
        const auto& open = v.regions.at(v.component.at(v.offsets.at(2)));
        return open.top && open.volumeMm3 == 200 &&
               v.regions[0].closed() != v.regions[1].closed();
    });

    run.run("Void integration honors the last interval and stays optional", [&]
    {
        auto s = chambers({"#.#", "#.#"});
        s->plan = LayerPlan(2, 1.5);
        const auto a = std::get<StackMetrics>(measureStack(s));
        const auto b = std::get<StackMetrics>(measureStack(s, StackMode::WithVoids));
        return !a.voids && !a.unresolvedVoids && !b.support &&
               a.totalMm3 == b.totalMm3 && b.voids.value().regions.at(0).volumeMm3 == 200;
    });

    run.run("Every stack mode matches independent cuts of staggered parts and supports", []
    {
        const auto s = sample({
            box({3}, 0, 0, 0, 2),
            box({4}, 20, 0, 1.25, 2.125),
            box({3, 7}, 2, 0, 0.25, 2.5)
        });
        s->plan = LayerPlan(s->bounds->maximum.z, 0.5);
        for (auto mode : {StackMode::MetricsOnly, StackMode::WithSupport,
                          StackMode::WithVoids, StackMode::WithDiagnostics})
        {
            const auto m = std::get<StackMetrics>(measureStack(s, mode));
            if (m.layers.size() != s->plan.size() || m.unresolvedSupport || m.unresolvedVoids)
                return false;
            if (m.support.has_value() != (mode == StackMode::WithSupport ||
                                         mode == StackMode::WithDiagnostics) ||
                m.voids.has_value() != (mode == StackMode::WithVoids ||
                                        mode == StackMode::WithDiagnostics)) return false;
            for (std::size_t i = 0; i < m.layers.size(); ++i)
            {
                const auto a = sliceLayer(s, i).areas().value();
                const auto& b = m.layers[i];
                if (a.parts != b.parts || a.supports != b.supports ||
                    a.overlap != b.overlap || a.total != b.total) return false;
            }
        }
        return true;
    });

    run.run("Midpoint filtering preserves the first failing index after an empty gap", []
    {
        const auto s = sample({box({1}, 0, 0, 0, 1), box({2}, 20, 0, 5.5, 2.5, true)});
        const auto f = std::get<StackFailure>(measureStack(s, StackMode::WithDiagnostics));
        // At 5.5 the missing triangle touches only a single vertex.
        return sliceLayer(s, 5).geometry.has_value() && !sliceLayer(s, 6).geometry &&
               f.reason == StackFailure::Reason::InvalidSection && f.layer == 6;
    });

    run.run("A bed footprint is not a new island", []
    {
        const auto solid = box({1});
        const ObjectState obj(*solid.mesh, solid.bounds);
        const auto r = findMeshIslands(obj, {}, 0.5);
        return r.layers == 20 && r.points.empty() && !r.unresolvedLayers;
    });

    run.run("Only the start of an elevated region produces a surface contact", []
    {
        const auto solid = box({1}, 0, 0, 4.1);
        ObjectState obj(*solid.mesh, solid.bounds);
        auto pose = obj.transform().pose();
        pose.translation = {7, -3, 1};
        obj.setPose(pose);
        const auto r = findMeshIslands(obj, {}, 0.5);
        if (r.points.size() != 1 || r.unresolvedLayers || r.unresolvedPoints) return false;
        const auto& point = r.points[0];
        const auto bound = point.anchor.worldPoint(obj);
        return point.layer == 10 && bound && std::abs(bound->z - 5.1) < 1e-9 &&
               std::abs(point.point.x - 7) < 1e-9 && point.anchor.worldNormal(obj)->z < 0;
    });

    run.run("An island in the first interval is compared with the bed section", []
    {
        const auto solid = box({1}, 0, 0, 0.01, 1);
        const ObjectState obj(*solid.mesh, solid.bounds);
        const auto r = findMeshIslands(obj, {}, 0.05);
        return r.points.size() == 1 && r.points.front().layer == 0;
    });

    run.run("Two separate islands, one saved support and no repeated floating markers", []
    {
        geometry::Mesh mesh;
        for (double x : {-9.0, 9.0})
        {
            const auto solid = box({1}, x, 0, 6, 4);
            const auto base = mesh.vertexCount();
            for (const auto& v : solid.mesh->vertices()) mesh.addVertex(v);
            for (const auto& face : solid.mesh->faces())
            {
                const auto [a,b,c] = face.indices;
                mesh.addFace(base+a, base+b, base+c);
            }
        }
        const ObjectState obj(mesh, geometry::boundingBox(mesh).value());
        const auto initial = findMeshIslands(obj, {}, 0.5);
        if (initial.points.size() != 2) return false;
        SceneState scene;
        scene.applyPrintVolume({64,64,40});
        const Support s(initial.points.front().anchor, ProjectedBase{},
                        supportPreset(SupportSize::Medium));
        const auto body = s.evaluate(obj, scene);
        if (!body.ready() || s.clearance(obj, scene) != Support::Approach::Clear) return false;
        const SliceSolid solid{{1,1}, body.mesh, body.bounds};
        const auto r = findMeshIslands(obj, std::span(&solid, 1), 0.5);
        return !r.unresolvedLayers && r.points.size() == 1 &&
               r.points[0].point.x * initial.points[0].point.x < 0;
    });

    run.run("A hole cannot receive the representative island marker", []
    {
        geometry::Mesh mesh;
        for (double scale : {1.0, 0.5})
        {
            const auto solid = box({1}, 0, 0, 4, 3);
            const auto base = mesh.vertexCount();
            for (const auto& v : solid.mesh->vertices())
                mesh.addVertex({scale*v.x, scale*v.y, v.z});
            for (const auto& face : solid.mesh->faces())
            {
                const auto [a,b,c] = face.indices;
                if (!base) mesh.addFace(a,b,c);
                else mesh.addFace(base+a, base+c, base+b);
            }
        }
        const ObjectState obj(mesh, geometry::boundingBox(mesh).value());
        const auto r = findMeshIslands(obj, {}, 0.5);
        if (r.points.size() != 1) return false;
        const auto& q = r.points.front().point;
        return std::abs(q.x) > 2.5 && std::abs(q.x) < 5 && q.z == 4;
    });

    run.run("Unresolved input is not counted as an empty lower layer", []
    {
        const auto solid = box({1}, 0, 0, 2, 5, true);
        const ObjectState obj(*solid.mesh, solid.bounds);
        const auto r = findMeshIslands(obj, {}, 0.5);
        return r.unresolvedLayers > 0 && r.points.empty();
    });

    run.run("A cancelled scan publishes no contacts", []
    {
        const auto solid = box({1}, 0, 0, 6, 4);
        const ObjectState obj(*solid.mesh, solid.bounds);
        std::stop_source stop;
        stop.request_stop();
        const auto r = findMeshIslands(obj, {}, 0.05, stop.get_token());
        return r.cancelled && r.points.empty();
    });

    return run.finish();
}