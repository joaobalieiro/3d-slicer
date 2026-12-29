#include "ImportTestSupport.hpp"
#include "geometry/MeshPrimitives.hpp"
#include "slicing/Regions.hpp"
#include "slicing/SliceLayer.hpp"

#include <algorithm>
#include <utility>

using namespace slicer;
using namespace slicer::slicing;

using tests::matchesScalar;

namespace
{
    // =========================================================
    // SECTION FIXTURES
    // =========================================================

    using XY = std::array<double, 2>;

    void loop(
        MeshSection& s,
        const std::vector<XY>& points
    )
    {
        const auto base = s.segments.size();

        const auto point = [&](std::size_t i)
        {
            return SectionPoint{
                points[i][0],
                points[i][1],
                {base + i, base + i}
            };
        };

        for (
            std::size_t i = 0;
            i < points.size();
            ++i
        )
        {
            s.segments.push_back({
                point(i),
                point((i + 1) % points.size()),
                base + i
            });
        }
    }

    void square(
        MeshSection& s,
        double x,
        double y,
        double side,
        bool cw = false
    )
    {
        std::vector<XY> p{
            {x, y},
            {x + side, y},
            {x + side, y + side},
            {x, y + side}
        };

        if (cw)
        {
            std::reverse(p.begin(), p.end());
        }

        loop(s, p);
    }

    // =========================================================
    // CLOSED SQUARE TUBE
    // =========================================================

    // One connected surface, including both rims.
    geometry::Mesh tube()
    {
        geometry::Mesh mesh;

        for (double h : {5.0, 2.0})
        {
            for (double z : {-5.0, 5.0})
            {
                mesh.addVertex({-h, -h, z});
                mesh.addVertex({ h, -h, z});
                mesh.addVertex({ h,  h, z});
                mesh.addVertex({-h,  h, z});
            }
        }

        const auto quad = [&](
            auto a,
            auto b,
            auto c,
            auto d
        )
        {
            mesh.addFace(a, b, c);
            mesh.addFace(a, c, d);
        };

        for (std::size_t i = 0; i < 4; ++i)
        {
            const auto j = (i + 1) % 4;

            quad(i, j, 4 + j, 4 + i);

            quad(
                8 + j,
                8 + i,
                12 + i,
                12 + j
            );

            quad(
                4 + i,
                4 + j,
                12 + j,
                12 + i
            );

            quad(j, i, 8 + i, 8 + j);
        }

        return mesh;
    }

    // =========================================================
    // COMPLETE STACK VALIDATION
    // =========================================================

    struct Expected
    {
        double area;

        std::size_t loops;
    };

    // Test-only integration of a single solid
    // using 1 mm layers.
    template<class Sample>
    bool stack(
        const geometry::Mesh& mesh,
        std::size_t count,
        double volume,
        Sample expected
    )
    {
        const auto bounds =
            geometry::boundingBox(mesh).value();

        scene::ObjectState object(mesh, bounds);

        auto pose = object.transform().pose();

        pose.translation.z = -bounds.minimum.z;

        object.setPose(pose);

        scene::SceneState state;

        state.applyPrintVolume({80, 80, 80});

        scene::SupportCollection supports;

        const SlicePart parts[] = {
            {7, object, supports}
        };

        const auto data = captureSliceScene(
            parts,
            state,
            1,
            1
        );

        if (
            data->state() != SliceState::Ready ||
            data->plan.size() != count
        )
        {
            return false;
        }

        double sum = 0;

        for (std::size_t i = 0; i < count; ++i)
        {
            const auto layer = data->plan.at(i);

            const auto r = classifyRegions(
                sectionMesh(
                    data->solids.at(0),
                    layer.plane
                )
            );

            const auto target = expected(i);

            if (
                !r.area ||
                !matchesScalar(
                    *r.area,
                    target.area
                ) ||
                r.boundaries.size() != target.loops
            )
            {
                return false;
            }

            sum += *r.area * layer.thickness();
        }

        const auto result = measureStack(data);

        const auto* m = std::get_if<StackMetrics>(
            &result
        );

        return matchesScalar(sum, volume) &&
               m &&
               m->layers.size() == count &&
               matchesScalar(m->partsMm3, volume) &&
               matchesScalar(m->totalMm3, volume) &&
               matchesScalar(
                   m->totalMl(),
                   volume / 1000.0
               ) &&
               m->addedMm3 == 0;
    }
}

int main()
{
    tests::TestRunner run;

    // =========================================================
    // EMPTY SECTION
    // =========================================================

    run.run(
        "An empty plane has a known zero area",
        []
        {
            const auto r =
                classifyRegions({{7, 3}, 2});

            return
                r.area == 0.0 &&
                r.boundaries.empty() &&
                !r.diagnostic &&
                r.contours.section.origin ==
                    SliceOrigin{7, 3} &&
                r.contours.section.z == 2;
        }
    );

    // =========================================================
    // COMPLETE GEOMETRIC MODELS
    // =========================================================

    run.run(
        "Solid cube has ten filled sections",
        []
        {
            return stack(
                geometry::makeCube(10),
                10,
                1000,
                [](auto)
                {
                    return Expected{100, 1};
                }
            );
        }
    );

    run.run(
        "A square through hole removes 16 mm^2 per layer",
        []
        {
            return stack(
                tube(),
                10,
                840,
                [](auto)
                {
                    return Expected{84, 2};
                }
            );
        }
    );

    run.run(
        "A centered cavity removes material in four layers",
        []
        {
            auto mesh = geometry::makeCube(10);

            const auto inner =
                geometry::makeCube(4);

            const auto base = mesh.vertexCount();

            for (const auto& p : inner.vertices())
            {
                mesh.addVertex(p);
            }

            // Reverse the inner shell so that its normal
            // points towards the modeled cavity.
            for (const auto& [v] : inner.faces())
            {
                mesh.addFace(
                    base + v[0],
                    base + v[2],
                    base + v[1]
                );
            }

            return stack(
                mesh,
                10,
                936,
                [](auto i)
                {
                    return i >= 3 && i < 7
                        ? Expected{84, 2}
                        : Expected{100, 1};
                }
            );
        }
    );

    run.run(
        "The open bridge span separates its two legs",
        []
        {
            geometry::Mesh m;

            const double x[] = {
                -20, -12, -12, 12,
                12, 20, 20, -20
            };

            const double z[] = {
                0, 0, 14, 14,
                0, 0, 20, 20
            };

            for (double y : {-10.0, 10.0})
            {
                for (
                    std::size_t i = 0;
                    i < 8;
                    ++i
                )
                {
                    m.addVertex({x[i], y, z[i]});
                }
            }

            const std::size_t caps[][3] = {
                {0, 1, 2},
                {0, 2, 7},
                {7, 2, 3},
                {7, 3, 6},
                {3, 4, 5},
                {3, 5, 6}
            };

            for (const auto& [a, b, c] : caps)
            {
                m.addFace(a, b, c);

                m.addFace(
                    8 + a,
                    8 + c,
                    8 + b
                );
            }

            for (std::size_t i = 0; i < 8; ++i)
            {
                const auto j = (i + 1) % 8;

                m.addFace(j, i, i + 8);

                m.addFace(j, i + 8, j + 8);
            }

            return stack(
                m,
                20,
                9280,
                [](auto i)
                {
                    return i < 14
                        ? Expected{320, 2}
                        : Expected{800, 1};
                }
            );
        }
    );

    // =========================================================
    // CONTAINMENT HIERARCHY
    // =========================================================

    run.run(
        "An island may precede both of its ancestors",
        []
        {
            MeshSection s{{7}, 2};

            square(s, 4, 4, 2);

            square(s, 3, 3, 4, true);

            square(s, 0, 0, 10);

            const auto r = classifyRegions(s);

            const auto& b = r.boundaries;

            return
                r.area == 88 &&
                b.size() == 3 &&
                b[0].role() == BoundaryRole::Island &&
                b[0].parent == 1 &&
                b[0].depth == 2 &&
                b[0].signedArea == 4 &&
                b[1].role() == BoundaryRole::Hole &&
                b[1].parent == 2 &&
                b[1].signedArea == -16 &&
                !b[2].parent &&
                b[2].role() == BoundaryRole::Exterior;
        }
    );

    run.run(
        "A concave hole can have its center outside the part",
        []
        {
            MeshSection s{{7}, 2};

            loop(s, {
                {0, 0},
                {10, 0},
                {10, 10},
                {7, 10},
                {7, 3},
                {3, 3},
                {3, 10},
                {0, 10}
            });

            loop(s, {
                {1, 1},
                {1, 9},
                {2, 9},
                {2, 2},
                {8, 2},
                {8, 9},
                {9, 9},
                {9, 1}
            });

            square(s, 4, 4, 2);

            const auto r = classifyRegions(s);

            return
                r.area == 54 &&
                r.boundaries.at(1).parent == 0 &&
                !r.boundaries.at(2).parent;
        }
    );

    run.run(
        "A ray through a diamond vertex counts once",
        []
        {
            MeshSection s{{7}, 2};

            loop(s, {
                {0, 5},
                {5, 0},
                {10, 5},
                {5, 10}
            });

            loop(s, {
                {4, 5},
                {5, 6},
                {6, 5},
                {5, 4}
            });

            return classifyRegions(s).area == 48;
        }
    );

    run.run(
        "Contained independent parts keep separate material",
        []
        {
            MeshSection a{{7}, 2};

            MeshSection b{{8}, 2};

            square(a, 0, 0, 10);

            square(b, 3, 3, 4);

            const auto outer = classifyRegions(a);

            const auto inner = classifyRegions(b);

            return
                outer.area == 100 &&
                inner.area == 16 &&
                !inner.boundaries.at(0).parent &&
                inner.contours.section.origin ==
                    SliceOrigin{8};
        }
    );

    // =========================================================
    // WINDING DIAGNOSTICS
    // =========================================================

    run.run(
        "An inward exterior is not silently reversed",
        []
        {
            MeshSection s{{7}, 2};

            square(s, 0, 0, 10, true);

            const auto r = classifyRegions(s);

            return
                !r.area &&
                r.diagnostic &&
                r.diagnostic->issue ==
                    RegionIssue::InconsistentWinding &&
                r.diagnostic->loop == 0 &&
                !r.diagnostic->other;
        }
    );

    run.run(
        "Same winding inside one solid is ambiguous",
        []
        {
            MeshSection s{{7}, 2};

            square(s, 0, 0, 10);

            square(s, 3, 3, 4);

            const auto r = classifyRegions(s);

            return
                !r.area &&
                r.boundaries.empty() &&
                r.diagnostic &&
                r.diagnostic->issue ==
                    RegionIssue::InconsistentWinding &&
                r.diagnostic->loop == 1 &&
                r.diagnostic->other == 0;
        }
    );

    // =========================================================
    // UPSTREAM DIAGNOSTICS
    // =========================================================

    run.run(
        "A broken component invalidates the full area",
        []
        {
            MeshSection s{{7}, 2};

            square(s, 0, 0, 10);

            square(s, 12, 0, 2);

            s.segments.pop_back();

            const auto r = classifyRegions(s);

            return
                !r.area &&
                !r.contours.clean() &&
                r.contours.loops.size() == 1;
        }
    );

    run.run(
        "Contact and crossing block classification",
        []
        {
            for (double x : {10.0, 9.0})
            {
                MeshSection s{{7}, 2};

                square(s, 0, 0, 10);

                square(s, x, 2, 4);

                const auto r = classifyRegions(s);

                if (
                    r.area ||
                    r.contours.diagnostics.empty()
                )
                {
                    return false;
                }
            }

            return true;
        }
    );

    run.run(
        "A mesh diagnostic survives a clean cycle",
        []
        {
            MeshSection s{{7}, 2};

            square(s, 0, 0, 10);

            s.diagnostics.push_back({
                SectionIssue::PrecisionLoss,
                37
            });

            const auto r = classifyRegions(s);

            return
                !r.area &&
                r.contours.section.diagnostics.at(0).face
                    == 37;
        }
    );

    // =========================================================
    // NUMERICAL PRECISION
    // =========================================================

    run.run(
        "Large translations preserve small local areas",
        []
        {
            MeshSection s{{7}, 2};

            square(s, 1e12, -1e12, 10);

            square(
                s,
                1e12 + 3,
                -1e12 + 3,
                4,
                true
            );

            return classifyRegions(s).area == 84;
        }
    );

    run.run(
        "A thin resolved wall is preserved",
        []
        {
            MeshSection s{{7}, 2};

            square(s, 0, 0, 1);

            square(
                s,
                1e-7,
                1e-7,
                1 - 2e-7,
                true
            );

            const auto r = classifyRegions(s);

            return
                r.area &&
                matchesScalar(
                    *r.area,
                    4e-7 - 4e-14,
                    1e-15
                );
        }
    );

    run.run(
        "Severe cancellation is not a zero area",
        []
        {
            MeshSection s{{7}, 2};

            square(s, 0, 0, 1);

            square(
                s,
                1e-15,
                1e-15,
                1 - 2e-15,
                true
            );

            const auto r = classifyRegions(s);

            return
                !r.area &&
                r.diagnostic &&
                !r.diagnostic->loop &&
                r.diagnostic->issue ==
                    RegionIssue::UncertainArea;
        }
    );

    run.run(
        "Overflow and underflow identify the affected loop",
        []
        {
            for (double side : {1e200, 1e-200})
            {
                MeshSection s{{7}, 2};

                square(s, 0, 0, side);

                const auto r = classifyRegions(s);

                if (
                    r.area ||
                    !r.diagnostic ||
                    r.diagnostic->loop != 0 ||
                    r.diagnostic->issue !=
                        RegionIssue::UncertainArea
                )
                {
                    return false;
                }
            }

            return true;
        }
    );

    run.run(
        "An uncertain ray reports both loops",
        []
        {
            MeshSection s{{7}, 2};

            loop(s, {
                {0, 0},
                {10, 10},
                {0, 10}
            });

            loop(s, {
                {8 - 9e-14, 8},
                {8.2, 9},
                {8.5, 9}
            });

            const auto r = classifyRegions(s);

            return
                !r.area &&
                r.diagnostic &&
                r.diagnostic->issue ==
                    RegionIssue::UncertainContainment &&
                r.diagnostic->loop == 1 &&
                r.diagnostic->other == 0;
        }
    );

    run.run("Spatial partition preserves shuffled parents and nested islands", []
    {
        MeshSection s{{7}, 2};
        for (int k = 0; k < 64; ++k)
        {
            const double x = (k * 13 % 8) * 16;
            const double y = (k / 8) * 16;
            square(s, x + 4, y + 4, 2);
            square(s, x, y, 10);
            square(s, x + 2, y + 2, 6, true);
        }
        const auto r = classifyRegions(std::move(s));
        if (r.area != 64 * 68 || r.boundaries.size() != 192)
            return false;
        for (std::size_t i = 0; i < 192; i += 3)
        {
            const auto& b = r.boundaries;
            if (b[i].depth != 2 || b[i].parent != i + 2 ||
                b[i + 1].depth != 0 || b[i + 1].parent ||
                b[i + 2].depth != 1 || b[i + 2].parent != i + 1)
                return false;
        }
        return true;
    });

    run.run("Indexed containment preserves the first uncertain pair", []
    {
        MeshSection s{{7}, 2};
        for (int k = 0; k < 32; ++k)
            square(s, -5 - 2 * k, k % 3, 1);
        loop(s, {{0, 0}, {10, 10}, {0, 10}});
        loop(s, {{8 - 9e-14, 8}, {8.2, 9}, {8.5, 9}});
        for (int k = 0; k < 32; ++k)
            square(s, 11 + k * 2, 7, 1);
        const auto r = classifyRegions(std::move(s));
        return !r.area && r.boundaries.empty() && r.diagnostic &&
               r.diagnostic->issue == RegionIssue::UncertainContainment &&
               r.diagnostic->loop == 33 && r.diagnostic->other == 32;
    });

    run.run("Equal X bounds and disjoint Y spans cannot create parents", []
    {
        MeshSection s{{7}, 2};
        for (int k = 0; k < 100; ++k)
            square(s, k % 2, k * 3, 1);
        const auto r = classifyRegions(std::move(s));
        return r.area == 100 && r.boundaries.size() == 100 &&
               std::all_of(r.boundaries.begin(), r.boundaries.end(),
                   [](const auto& b) { return !b.parent && b.depth == 0; });
    });

    return run.finish();
}