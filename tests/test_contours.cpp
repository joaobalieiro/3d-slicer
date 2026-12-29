#include "ImportTestSupport.hpp"
#include "geometry/MeshPrimitives.hpp"
#include "slicing/Contours.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

using namespace slicer;
using namespace slicer::slicing;

namespace
{
    // =========================================================
    // TEST FIXTURES
    // =========================================================

    void addLoop(
        MeshSection& s,
        std::vector<SectionPoint> points
    )
    {
        for (
            std::size_t i = 0;
            i < points.size();
            ++i
        )
        {
            s.segments.push_back({
                points[i],
                points[(i + 1) % points.size()],
                s.segments.size()
            });
        }
    }

    bool has(
        const ContourSet& r,
        ContourIssue issue
    )
    {
        for (const auto& d : r.diagnostics)
        {
            if (d.issue == issue)
            {
                return true;
            }
        }

        return false;
    }

    // Independent check of continuity and winding
    // for these fixtures.
    double signedArea(
        const ContourSet& r,
        const Contour& loop
    )
    {
        const auto& edges =
            r.section.segments;

        double sum = 0;

        for (
            std::size_t i = 0;
            i < loop.size();
            ++i
        )
        {
            const auto& e =
                edges.at(loop[i]);

            const auto& next =
                edges.at(
                    loop[(i + 1) % loop.size()]
                );

            if (e.to.key != next.from.key)
            {
                throw std::logic_error(
                    "Broken loop."
                );
            }

            sum +=
                e.from.x * e.to.y -
                e.from.y * e.to.x;
        }

        return sum / 2;
    }
}

int main()
{
    tests::TestRunner run;

    // =========================================================
    // REFERENCE SQUARE
    // =========================================================

    const SectionPoint a{
        0, 0, {0, 0}
    };

    const SectionPoint b{
        4, 0, {1, 1}
    };

    const SectionPoint c{
        4, 4, {2, 2}
    };

    const SectionPoint d{
        0, 4, {3, 3}
    };

    MeshSection square{
        {7, 2},
        1.5
    };

    addLoop(square, {a, b, c, d});

    // =========================================================
    // VALID SECTIONS
    // =========================================================

    run.run(
        "Empty sections stay empty",
        []
        {
            const auto r =
                buildContours({{7}, 2});

            return r.clean() &&
                   r.loops.empty();
        }
    );

    run.run(
        "A cube keeps all eight oriented triangle fragments",
        []
        {
            const auto mesh =
                std::make_shared<const geometry::Mesh>(
                    geometry::makeCube(10)
                );

            const SliceSolid cube{
                {8},
                mesh,
                geometry::boundingBox(*mesh).value()
            };

            const auto r =
                buildContours(
                    sectionMesh(cube, 0.75)
                );

            return r.clean() &&
                   r.loops.size() == 1 &&
                   r.loops[0].size() == 8 &&
                   tests::matchesScalar(
                       signedArea(r, r.loops[0]),
                       100
                   );
        }
    );

    run.run(
        "Shuffling the segments preserves the start and face order",
        [&]
        {
            auto s = square;

            std::reverse(
                s.segments.begin(),
                s.segments.end()
            );

            const auto r = buildContours(s);

            const auto& loop = r.loops.at(0);

            for (
                std::size_t i = 0;
                i < loop.size();
                ++i
            )
            {
                if (
                    r.section.segments.at(
                        loop[i]
                    ).face != i
                )
                {
                    return false;
                }
            }

            return r.clean() &&
                   loop.size() == 4 &&
                   r.section.z == 1.5 &&
                   r.section.origin == SliceOrigin{7, 2};
        }
    );

    run.run(
        "Nested loops retain opposite winding",
        [&]
        {
            auto s = square;

            addLoop(s, {
                {1, 1, {4, 4}},
                {1, 3, {5, 5}},
                {3, 3, {6, 6}},
                {3, 1, {7, 7}}
            });

            const auto r = buildContours(s);

            return r.clean() &&
                   r.loops.size() == 2 &&
                   signedArea(r, r.loops[0]) == 16 &&
                   signedArea(r, r.loops[1]) == -4;
        }
    );

    run.run(
        "Two disjoint islands are separate cycles",
        [&]
        {
            auto s = square;

            addLoop(s, {
                {5, 0, {4, 4}},
                {6, 0, {5, 5}},
                {5, 1, {6, 6}}
            });

            const auto r = buildContours(s);

            return r.clean() &&
                   r.loops.size() == 2;
        }
    );

    // =========================================================
    // CONNECTIVITY DIAGNOSTICS
    // =========================================================

    run.run(
        "Both ends of an open chain are reported",
        [&]
        {
            auto s = square;

            s.segments.pop_back();

            const auto r = buildContours(s);

            return r.loops.empty() &&
                   r.diagnostics.size() == 2 &&
                   has(r, ContourIssue::OpenEnd) &&
                   r.diagnostics[0].node == a.key &&
                   r.diagnostics[1].node == d.key;
        }
    );

    run.run(
        "A branch cannot choose a continuation",
        [&]
        {
            auto s = square;

            s.segments.push_back({
                a,
                {-1, -1, {4, 4}},
                4
            });

            const auto r = buildContours(s);

            return r.loops.empty() &&
                   has(r, ContourIssue::Branch);
        }
    );

    run.run(
        "A reversed edge is not automatically repaired",
        [&]
        {
            auto s = square;

            std::swap(
                s.segments[1].from,
                s.segments[1].to
            );

            const auto r = buildContours(s);

            return r.loops.empty() &&
                   has(r, ContourIssue::WrongDirection);
        }
    );

    // =========================================================
    // GEOMETRIC CONFLICTS
    // =========================================================

    run.run(
        "A bow tie identifies both crossing segments",
        [&]
        {
            MeshSection s{
                {7},
                2
            };

            addLoop(s, {a, c, b, d});

            const auto r = buildContours(s);

            const auto& issue =
                r.diagnostics.at(0);

            return r.loops.empty() &&
                   issue.issue == ContourIssue::Crossing &&
                   issue.segment == 0 &&
                   issue.other == 2;
        }
    );

    run.run(
        "Near-axis seams remain connected across roundoff",
        [&]
        {
            MeshSection s{{7}, 2};
            const double eps = std::numeric_limits<double>::epsilon();

            addLoop(s, {
                a,
                {2, eps, {4, 4}},
                b,
                {std::nextafter(4.0, 0.0), 2, {5, 5}},
                c,
                d
            });

            const auto r = buildContours(s);

            return r.clean() && r.loops.size() == 1 &&
                   tests::matchesScalar(signedArea(r, r.loops[0]), 16);
        }
    );

    run.run(
        "An almost reversed edge remains ambiguous",
        [&]
        {
            MeshSection s{{7}, 2};
            const double eps = std::numeric_limits<double>::epsilon();

            addLoop(s, {
                a,
                {4, eps, {1, 1}},
                {2, 2 * eps, {2, 2}},
                d
            });

            const auto r = buildContours(s);

            return std::any_of(
                r.diagnostics.begin(),
                r.diagnostics.end(),
                [](const ContourDiagnostic& issue)
                {
                    return issue.issue == ContourIssue::ContactOrAmbiguity &&
                           issue.segment == 0 && issue.other == 1;
                }
            );
        }
    );

    run.run(
        "Overlapping adjacent edges are rejected",
        [&]
        {
            MeshSection s{
                {7},
                2
            };

            addLoop(s, {
                a,
                b,
                {2, 0, {4, 4}},
                d
            });

            const auto r = buildContours(s);

            return r.loops.empty() &&
                   has(
                       r,
                       ContourIssue::ContactOrAmbiguity
                   );
        }
    );

    run.run(
        "Coincident positions with distinct keys stay distinct",
        [&]
        {
            auto s = square;

            s.segments.back().to.key = {9, 9};

            const auto r = buildContours(s);

            return r.loops.empty() &&
                   has(r, ContourIssue::OpenEnd) &&
                   has(
                       r,
                       ContourIssue::ContactOrAmbiguity
                   );
        }
    );

    // =========================================================
    // NUMERICAL AND STRUCTURAL VALIDATION
    // =========================================================

    run.run(
        "Even a one-step gap is never welded",
        [&]
        {
            auto s = square;

            s.segments.front().to = {
                std::nextafter(4.0, 0.0),
                0,
                {9, 9}
            };

            const auto r = buildContours(s);

            return r.loops.empty() &&
                   has(r, ContourIssue::OpenEnd);
        }
    );

    run.run(
        "The same key cannot name two positions",
        [&]
        {
            auto s = square;

            s.segments.front().to.x = 3;

            const auto r = buildContours(s);

            return r.loops.empty() &&
                   has(r, ContourIssue::KeyMismatch);
        }
    );

    run.run(
        "Zero length is diagnosed",
        [&]
        {
            auto s = square;

            s.segments.front().to = a;

            const auto r = buildContours(s);

            return r.loops.empty() &&
                   has(r, ContourIssue::InvalidSegment);
        }
    );

    // =========================================================
    // PARTIAL INSPECTION AND DIAGNOSTIC PRESERVATION
    // =========================================================

    run.run(
        "An intact cycle survives a separate open chain for inspection",
        [&]
        {
            auto s = square;

            s.segments.push_back({
                {6, 0, {4, 4}},
                {7, 0, {5, 5}},
                42
            });

            const auto r = buildContours(s);

            return !r.clean() &&
                   r.loops.size() == 1 &&
                   r.section.segments.size() == 5 &&
                   r.section.segments.at(
                       r.diagnostics.at(0).segment
                   ).face == 42;
        }
    );

    run.run(
        "Upstream diagnostics remain attached",
        [&]
        {
            auto s = square;

            s.diagnostics.push_back({
                SectionIssue::PrecisionLoss,
                37
            });

            const auto r = buildContours(s);

            return !r.clean() &&
                   r.loops.size() == 1 &&
                   r.section.diagnostics.at(0).face == 37;
        }
    );

    run.run(
        "Non-finite coordinates are rejected before sorting",
        [&]
        {
            auto s = square;

            s.segments.front().from.x =
                std::numeric_limits<double>::quiet_NaN();

            try
            {
                (void)buildContours(s);
            }
            catch (const std::invalid_argument&)
            {
                return true;
            }

            return false;
        }
    );

    run.run("Disjoint contours sharing an X interval retain their winding and order", []
    {
        MeshSection s{{6}, 0};
        for (std::size_t i = 0; i < 512; ++i)
        {
            const double y = 2 * static_cast<double>(i);
            const auto k = (std::numeric_limits<std::size_t>::max)() - 4 * i - 3;
            addLoop(s, {
                {0,y,{k,k}}, {1,y,{k+1,k+1}}, {1,y+1,{k+2,k+2}}, {0,y+1,{k+3,k+3}}
            });
        }
        s.segments[0].from.key = {0, 0};
        s.segments[3].to.key = {0, 0};
        const auto r = buildContours(std::move(s));
        if (!r.clean() || r.loops.size() != 512 || r.loops.front()[0] != 0 ||
            r.loops.at(1)[0] != 4 * 511) return false;
        for (const auto& loop : r.loops)
            if (loop.size() != 4 || signedArea(r, loop) != 1) return false;
        return true;
    });

    run.run("The Y sweep returns crossings in original X order after degree issues", []
    {
        MeshSection s{{1}, 0};
        constexpr std::size_t count = 128;
        for (std::size_t i = 0; i < count; ++i)
        {
            const double y = 3 * static_cast<double>(count-i);
            const auto k = 4 * i;
            s.segments.push_back({{0,y,{k,k}}, {4,y+1,{k+1,k+1}}, 2*i});
            s.segments.push_back({{1,y+1,{k+2,k+2}}, {3,y,{k+3,k+3}}, 2*i+1});
        }
        const auto r = buildContours(std::move(s));
        if (r.diagnostics.size() != count * 5 || !r.loops.empty()) return false;
        for (std::size_t i = 0; i < count; ++i)
        {
            const auto& issue = r.diagnostics[4*count+i];
            if (issue.issue != ContourIssue::Crossing ||
                issue.segment != 2*i || issue.other != 2*i+1) return false;
        }
        return true;
    });

    run.run("Mismatches precede the invalid segment even when both keys coincide", [&]
    {
        auto s = square;
        s.segments.push_back({{1,1,a.key}, {2,1,a.key}, 42});
        const auto r = buildContours(std::move(s));
        const auto& ds = r.diagnostics;
        return ds.size() == 3 &&
               ds[0].issue == ContourIssue::KeyMismatch && ds[0].other == 0 &&
               ds[1].issue == ContourIssue::KeyMismatch && ds[1].other == 0 &&
               ds[2].issue == ContourIssue::InvalidSegment && ds[2].segment == 4;
    });

    run.run("Unrelated endpoints sharing a coordinate are not welded", []
    {
        MeshSection s{{2}, 1};
        s.segments.push_back({{0,0,{0,0}}, {1,1,{1,1}}, 0});
        s.segments.push_back({{1,1,{2,2}}, {2,2,{3,3}}, 1});
        const auto r = buildContours(std::move(s));
        return has(r, ContourIssue::ContactOrAmbiguity) && has(r, ContourIssue::OpenEnd);
    });

    run.run("Many endpoints with one first index retain distinct second indices", []
    {
        MeshSection s{{2}, 1};
        for (std::size_t i = 0; i < 300; ++i)
        {
            const auto k = 4 * (300-i);
            const double x = 3 * static_cast<double>(i);
            addLoop(s, {{x,0,{9,k}},{x+1,0,{9,k+1}},{x+1,1,{9,k+2}},{x,1,{9,k+3}}});
        }
        const auto r = buildContours(std::move(s));
        return r.clean() && r.loops.size() == 300 && r.loops.front().front() == 4*299;
    });

    run.run("Bucket boundaries keep close crossings in exact X order", []
    {
        MeshSection s{{6}, 0};
        constexpr std::size_t pairs = 144;
        for (std::size_t i = 0; i < pairs; ++i)
        {
            const double x = 4.0 * static_cast<double>(pairs - i);
            const double x1 = std::nextafter(x, x + 1.0);
            const auto k = 4 * i;
            s.segments.push_back({{x1, 0, {k,k}}, {x+2, 2, {k+1,k+1}}, 2*i});
            s.segments.push_back({{x, 2, {k+2,k+2}}, {x+2, 0, {k+3,k+3}}, 2*i+1});
        }
        const auto r = buildContours(std::move(s));
        if (r.diagnostics.size() != 5 * pairs)
            return false;
        for (std::size_t j = 0; j < pairs; ++j)
        {
            const auto i = pairs - 1 - j;
            const auto& d = r.diagnostics[4*pairs + j];
            if (d.issue != ContourIssue::Crossing || d.segment != 2*i+1 || d.other != 2*i)
                return false;
        }
        return true;
    });

    run.run("Extreme finite bounds retain every open end", []
    {
        MeshSection s{{3}, 0};
        const auto limit = (std::numeric_limits<double>::max)();
        for (std::size_t i = 0; i < 256; ++i)
        {
            const auto k = 2*i;
            const double x = i == 0 ? -limit : i == 1 ? limit : static_cast<double>(i);
            s.segments.push_back({{x, 0, {k,k}}, {x, 1, {k+1,k+1}}, i});
        }
        const auto r = buildContours(std::move(s));
        return r.diagnostics.size() == 512 &&
            std::all_of(r.diagnostics.begin(), r.diagnostics.end(),
                [](const auto& d) { return d.issue == ContourIssue::OpenEnd; });
    });

    run.run("A subnormal projection range keeps distinct coordinates", []
    {
        MeshSection s{{4}, 1};
        const auto step = (std::numeric_limits<double>::denorm_min)();
        for (std::size_t i = 0; i < 192; ++i)
        {
            const auto k = 2*i;
            const double x = step * static_cast<double>(191 - i);
            s.segments.push_back({{x, 0, {k,k}}, {x, 1, {k+1,k+1}}, i});
        }
        const auto r = buildContours(std::move(s));
        return r.diagnostics.size() == 384 && !has(r, ContourIssue::ContactOrAmbiguity);
    });

    run.run("A directed joint turning back along the same line stays ambiguous", []
    {
        for (bool reverse : {false, true})
        {
            MeshSection s{{4}, 0};
            s.segments.push_back({{0, 0, {0,0}}, {3, 3, {1,1}}, 0});
            s.segments.push_back({{3, 3, {1,1}}, {1, 1, {2,2}}, 1});
            if (reverse)
                for (auto& e : s.segments)
                    std::swap(e.from, e.to);
            const auto r = buildContours(std::move(s));
            if (!has(r, ContourIssue::ContactOrAmbiguity) ||
                r.diagnostics.size() != 3 || !r.loops.empty())
                return false;
        }
        return true;
    });

    run.run("Large shuffled contours keep a sharp corner and a straight seam", []
    {
        MeshSection s{{8}, 0};
        for (std::size_t i = 0; i < 64; ++i)
        {
            const auto k = i * 5;
            const double x = 6 * static_cast<double>((i * 13) % 64);
            addLoop(s, {{x,0,{k,k}}, {x+2,0,{k+1,k+1}}, {x+4,0,{k+2,k+2}},
                        {x+1,1,{k+3,k+3}}, {x,2,{k+4,k+4}}});
        }
        std::reverse(s.segments.begin(), s.segments.end());
        const auto r = buildContours(std::move(s));
        if (!r.clean() || r.loops.size() != 64)
            return false;
        for (std::size_t i = 0; i < 64; ++i)
            if (r.loops[i].size() != 5 || signedArea(r, r.loops[i]) != 3 ||
                r.section.segments[r.loops[i].front()].face != i * 5)
                return false;
        return true;
    });

    return run.finish();
}