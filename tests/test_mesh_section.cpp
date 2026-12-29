#include "ImportTestSupport.hpp"
#include "geometry/MeshPrimitives.hpp"
#include "slicing/MeshSection.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>

namespace
{
    using namespace slicer::slicing;

    bool sameSection(const MeshSection& a, const MeshSection& b)
    {
        const auto sameBits = [](double x, double y)
        {
            return std::bit_cast<std::uint64_t>(x) == std::bit_cast<std::uint64_t>(y);
        };
        const auto point = [&](const SectionPoint& p, const SectionPoint& q)
        {
            return p.key == q.key && sameBits(p.x, q.x) && sameBits(p.y, q.y);
        };

        if (a.origin != b.origin || !sameBits(a.z, b.z) ||
            a.segments.size() != b.segments.size() ||
            a.diagnostics.size() != b.diagnostics.size()) return false;

        for (std::size_t i = 0; i < a.segments.size(); ++i)
        {
            const auto& x = a.segments[i];
            const auto& y = b.segments[i];
            if (x.face != y.face || !point(x.from, y.from) || !point(x.to, y.to))
                return false;
        }
        for (std::size_t i = 0; i < a.diagnostics.size(); ++i)
        {
            const auto& x = a.diagnostics[i];
            const auto& y = b.diagnostics[i];
            if (x.issue != y.issue || x.face != y.face || x.otherFace != y.otherFace)
                return false;
        }
        return true;
    }
}

int main()
{
    using namespace slicer;
    using namespace slicer::slicing;

    tests::TestRunner run;

    // =========================================================
    // REFERENCE CUBE
    // =========================================================

    const auto cube = geometry::makeCube(10);

    scene::ObjectState object(
        cube,
        geometry::boundingBox(cube).value()
    );

    auto pose = object.transform().pose();

    pose.translation.z = 5;

    object.setPose(pose);

    scene::SceneState session;

    session.applyPrintVolume({40, 40, 40});

    scene::SupportCollection supports;

    const SlicePart parts[] = {
        {7, object, supports}
    };

    const auto data =
        captureSliceScene(parts, session, 1, 1);

    const auto& solid = data->solids.at(0);

    // =========================================================
    // TEST HELPERS
    // =========================================================

    const auto clean = [](
        const MeshSection& s,
        std::size_t n
    )
    {
        return s.diagnostics.empty() &&
               s.segments.size() == n;
    };

    const auto cut = [](
        const geometry::Mesh& mesh,
        double z
    )
    {
        return sectionMesh(
            {
                {9},
                std::make_shared<const geometry::Mesh>(mesh),
                geometry::boundingBox(mesh).value()
            },
            z
        );
    };

    // =========================================================
    // CUBE SECTIONS
    // =========================================================

    run.run(
        "All ten cube samples have eight directed segments",
        [&]
        {
            for (
                std::size_t i = 0;
                i < data->plan.size();
                ++i
            )
            {
                const auto z =
                    data->plan.at(i).plane;

                const auto s =
                    sectionMesh(solid, z);

                if (
                    !clean(s, 8) ||
                    s.z != z ||
                    s.origin != solid.origin
                )
                {
                    return false;
                }

                double length = 0;

                for (const auto& line : s.segments)
                {
                    const auto& a = line.from;
                    const auto& b = line.to;

                    if (
                        line.face < 4 ||
                        a.x * b.y <= a.y * b.x
                    )
                    {
                        return false;
                    }

                    length += std::hypot(
                        b.x - a.x,
                        b.y - a.y
                    );
                }

                if (!tests::matchesScalar(length, 40))
                {
                    return false;
                }
            }

            return data->plan.size() == 10;
        }
    );

    run.run(
        "Shared edge keys reproduce identical XY coordinates",
        [&]
        {
            const auto s = sectionMesh(solid, 3.17);

            for (const auto& a : s.segments)
            {
                int matches = 0;

                for (const auto& b : s.segments)
                {
                    if (
                        a.to.key == b.from.key &&
                        a.to.x == b.from.x &&
                        a.to.y == b.from.y
                    )
                    {
                        ++matches;
                    }
                }

                if (matches != 1)
                {
                    return false;
                }
            }

            return clean(s, 8);
        }
    );

    run.run(
        "The bed includes four sides without cap diagonals",
        [&]
        {
            return clean(sectionMesh(solid, 0), 4);
        }
    );

    run.run(
        "The top and exterior are empty",
        [&]
        {
            return clean(sectionMesh(solid, 10), 0) &&
                   clean(sectionMesh(solid, -1), 0) &&
                   clean(sectionMesh(solid, 11), 0);
        }
    );

    // =========================================================
    // REFERENCE TRIANGLE
    // =========================================================

    geometry::Mesh triangle;

    triangle.addVertex({0, 0, 0});
    triangle.addVertex({4, 0, 0});
    triangle.addVertex({0, 2, 2});

    triangle.addFace(0, 1, 2);

    run.run(
        "Transverse triangle preserves its face and direction",
        [&]
        {
            const auto s = cut(triangle, 1);

            const auto& line = s.segments.at(0);

            return clean(s, 1) &&
                   line.face == 0 &&
                   line.from.x == 0 &&
                   line.from.y == 1 &&
                   line.to.x == 2 &&
                   line.to.y == 1;
        }
    );

    // =========================================================
    // COPLANAR EDGES AND TANGENCIES
    // =========================================================

    run.run(
        "Two upper faces cancel a tangential edge",
        [&]
        {
            auto m = triangle;

            m.addVertex({0, -2, 2});

            m.addFace(1, 0, 3);

            return clean(cut(m, 0), 0);
        }
    );

    run.run(
        "Faces on opposite sides keep the shared edge once",
        [&]
        {
            auto m = triangle;

            m.addVertex({0, -2, -2});

            m.addFace(1, 0, 3);

            return clean(cut(m, 0), 1);
        }
    );

    run.run(
        "Opposite duplicate faces are not a tangential ridge",
        [&]
        {
            auto m = triangle;

            m.addFace(1, 0, 2);

            const auto s = cut(m, 0);

            const auto& d = s.diagnostics.at(0);

            return s.segments.empty() &&
                   d.issue == SectionIssue::DuplicateSegment &&
                   d.face == 1 &&
                   d.otherFace == 0;
        }
    );

    run.run(
        "A vertex crossing uses the original vertex key",
        [&]
        {
            geometry::Mesh m;

            m.addVertex({0, 0, 1});
            m.addVertex({2, 0, 0});
            m.addVertex({2, 0, 2});

            m.addFace(0, 1, 2);

            const auto s = cut(m, 1);

            return clean(s, 1) &&
                   s.segments.at(0).from.key == SectionKey{0, 0} &&
                   s.segments.at(0).to.key == SectionKey{1, 2} &&
                   clean(cut(m, 0), 0);
        }
    );

    // =========================================================
    // NUMERICAL PRECISION
    // =========================================================

    run.run(
        "A thin section one step below the apex survives",
        [&]
        {
            const auto s = cut(
                triangle,
                std::nextafter(2.0, 0.0)
            );

            return clean(s, 1) &&
                   s.segments.at(0).to.x > 0;
        }
    );

    run.run(
        "One step above the plane is not coplanar",
        [&]
        {
            geometry::Mesh m;

            m.addVertex({0, 0, 1});
            m.addVertex({1, 0, 1});

            m.addVertex({
                0,
                1,
                std::nextafter(1.0, 2.0)
            });

            m.addFace(0, 1, 2);

            return clean(cut(m, 1), 1);
        }
    );

    run.run(
        "Rounding distinct hits onto one point is reported",
        [&]
        {
            geometry::Mesh m;

            m.addVertex({2, 1, -1});
            m.addVertex({1, 2, -1});
            m.addVertex({1, 1, 1});

            m.addFace(0, 1, 2);

            const auto s = cut(
                m,
                std::nextafter(1.0, 0.0)
            );

            return s.segments.empty() &&
                   s.diagnostics.at(0).issue ==
                       SectionIssue::PrecisionLoss;
        }
    );

    // =========================================================
    // INVALID GEOMETRY AND INPUTS
    // =========================================================

    run.run(
        "An active collinear face is diagnosed",
        [&]
        {
            auto m = triangle;

            m.addVertex({0, 1, 1});

            m.addFace(0, 3, 2);

            const auto s = cut(m, 0.5);

            return s.segments.size() == 1 &&
                   s.diagnostics.at(0).face == 1 &&
                   s.diagnostics.at(0).issue ==
                       SectionIssue::DegenerateFace;
        }
    );

    run.run(
        "A non-finite plane is rejected",
        [&]
        {
            try
            {
                (void)sectionMesh(
                    solid,
                    std::numeric_limits<double>::infinity()
                );
            }
            catch (const std::invalid_argument&)
            {
                return true;
            }

            return false;
        }
    );

    // =========================================================
    // MANUAL SUPPORT INTEGRATION
    // =========================================================

    run.run(
        "The support shaft is sliced below the elevated part",
        [&]
        {
            pose.translation.z = 15;

            object.setPose(pose);

            const auto anchor =
                scene::SupportAnchor::pick(
                    object,
                    {{1, 0, 0}, {0, 0, 1}, 30}
                ).value();

            const scene::SupportProfile profile{
                2,
                1,
                0.5,
                1,
                2,
                2,
                1,
                8
            };

            const auto id = supports.insert(
                scene::Support(
                    anchor,
                    scene::ProjectedBase{},
                    profile
                ),
                object,
                session
            ).value();

            const auto next =
                captureSliceScene(
                    parts,
                    session,
                    1,
                    2
                );

            const auto z =
                next->plan.at(4).plane;

            const auto s =
                sectionMesh(
                    next->solids.at(1),
                    z
                );

            return next->state() == SliceState::Ready &&
                   s.origin == SliceOrigin{7, id} &&
                   clean(s, 16) &&
                   clean(
                       sectionMesh(
                           next->solids.at(0),
                           z
                       ),
                       0
                   );
        }
    );

    // Compare the ordered sweep against independent direct cuts, including
    // endpoint identities, floating-point bits and duplicate diagnostics.
    const auto verify = [](const geometry::Mesh& m, const LayerPlan& plan)
    {
        SliceSolid input{{77, 9}, std::make_shared<const geometry::Mesh>(m),
                         geometry::boundingBox(m).value()};
        SectionSweep sweep(input, plan);
        for (std::size_t i = 0; i < plan.size(); ++i)
        {
            const auto z = plan.at(i).plane;
            const auto direct = sectionMesh(input, z);
            const auto actual = sweep.next();
            if (!sameSection(direct, actual)) return false;

            std::size_t active = 0;
            for (const auto& f : m.faces())
            {
                const auto& v = m.vertices();
                const auto [a, b, c] = f.indices;
                const auto low = (std::min)({v[a].z, v[b].z, v[c].z});
                const auto high = (std::max)({v[a].z, v[b].z, v[c].z});
                if (low <= z && z < high) ++active;
            }
            if (sweep.lastVisits() < active || sweep.lastVisits() > m.faceCount())
                return false;
        }
        return true;
    };

    run.run("Ordered sweep skips both horizontal cube caps", [&]
    {
        SectionSweep a(solid, data->plan), b(solid, data->plan);
        for (std::size_t i = 0; i < data->plan.size(); ++i)
        {
            const auto actual = a.next();
            if (a.lastVisits() != 8 || !sameSection(actual, b.next()) ||
                !sameSection(actual, sectionMesh(solid, data->plan.at(i).plane)))
                return false;
        }
        try { (void)a.next(); }
        catch (const std::out_of_range&) { return true; }
        return false;
    });

    const auto triangleAt = [](geometry::Mesh& m, double low, double high, double x)
    {
        const auto a = m.addVertex({x, 0, low});
        const auto b = m.addVertex({x + 1, 0, low});
        const auto c = m.addVertex({x, 1, high});
        m.addFace(a, b, c);
    };

    run.run("Include low endpoint and exclude high at exact and adjacent samples", [&]
    {
        geometry::Mesh m;
        const LayerPlan plan(3.25, 1.0);
        for (const double z : {0.5, 1.5, 2.5, 3.125})
        {
            triangleAt(m, z, std::nextafter(z, 4.0), 0);
            triangleAt(m, std::nextafter(z, 0.0), z, 1);
            triangleAt(m, z, z, 2);
            triangleAt(m, z, z + 0.1, 3);
        }
        SectionSweep sweep({{3}, std::make_shared<const geometry::Mesh>(m),
                            geometry::boundingBox(m).value()}, plan);
        for (std::size_t i = 0; i < plan.size(); ++i)
        {
            const auto s = sweep.next();
            if (s.segments.size() != 2 || sweep.lastVisits() != 2) return false;
        }
        return verify(m, plan);
    });

    run.run("Empty ranges, negative heights and a shortened last interval", [&]
    {
        geometry::Mesh m;
        triangleAt(m, -1.0, 0.1, 0);
        triangleAt(m, 0.6, 1.2, 1);
        triangleAt(m, 4.05, 4.19, 2);
        triangleAt(m, 7, 9, 3);
        return verify(m, LayerPlan(4.2, 1)) && verify(m, LayerPlan(4.2, 8)) &&
               verify(m, LayerPlan(std::nextafter(4.0, 5.0), 0.1));
    });

    run.run("Arrivals merge with survivors in the original diagnostic order", [&]
    {
        geometry::Mesh m;
        triangleAt(m, 1.5, 3.5, 0);
        triangleAt(m, 0, 3.2, 1);
        m.addFace(0, 1, 2);
        m.addFace(3, 4, 5);
        m.addFace(0, 0, 2);
        m.addFace(3, 5, 4);
        triangleAt(m, 0, 0.6, 3);
        return verify(m, LayerPlan(5, 1));
    });

    run.run("Sparse starts retain long-lived triangles without copying them per layer", [&]
    {
        geometry::Mesh m;
        triangleAt(m, 0, 100, 0);
        triangleAt(m, 50.5, 90.5, 1);
        triangleAt(m, 99.9, 100, 2);
        return verify(m, LayerPlan(100, 0.125));
    });

    run.run("Many nonmonotone faces agree at all rounded midpoint samples", [&]
    {
        geometry::Mesh m;
        for (int i = 0; i < 401; ++i)
        {
            const double z = ((i * 113) % 211 - 10) * 0.03125;
            triangleAt(m, z, z + (i * 19 % 37) * 0.0078125, i);
        }
        return verify(m, LayerPlan(6.27, 0.05)) && verify(m, LayerPlan(6.25, 0.125));
    });

    run.run("An empty solid and an invalid layer plan are rejected", [&]
    {
        try { (void)SectionSweep(solid, LayerPlan(0, 1)); }
        catch (const std::invalid_argument&)
        {
            auto missing = solid;
            missing.mesh.reset();
            try { (void)SectionSweep(missing, data->plan); }
            catch (const std::invalid_argument&) { return true; }
        }
        return false;
    });

    run.run("Duplicate groups and invalid faces retain input diagnostic order", [&]
    {
        geometry::Mesh m;
        for (double x : {0.0, 2.0})
        {
            m.addVertex({x, 0, 0});
            m.addVertex({x + 1, 0, 0});
            m.addVertex({x, 1, 1});
        }
        m.addFace(3, 4, 5);
        m.addFace(0, 1, 2);
        m.addFace(4, 3, 5);
        m.addFace(1, 1, 2);
        m.addFace(0, 1, 2);
        m.addFace(3, 4, 5);
        const auto s = cut(m, 0);
        const auto& d = s.diagnostics;
        return s.segments.empty() && d.size() == 4 &&
               d[0].issue == SectionIssue::DuplicateSegment && d[0].face == 2 && d[0].otherFace == 0 &&
               d[1].issue == SectionIssue::DegenerateFace && d[1].face == 3 && !d[1].otherFace &&
               d[2].issue == SectionIssue::DuplicateSegment && d[2].face == 4 && d[2].otherFace == 1 &&
               d[3].issue == SectionIssue::DuplicateSegment && d[3].face == 5 && d[3].otherFace == 0;
    });

    run.run("Third incidence after tangency still identifies the first face", [&]
    {
        geometry::Mesh m;
        m.addVertex({0, 0, 0});
        m.addVertex({1, 0, 0});
        m.addVertex({0, 1, 1});
        m.addVertex({0, -1, 1});
        m.addVertex({1, 1, 2});
        m.addFace(0, 1, 2);
        m.addFace(1, 0, 3);
        m.addFace(0, 1, 4);
        const auto s = cut(m, 0);
        return s.segments.empty() && s.diagnostics.size() == 1 &&
               s.diagnostics[0].issue == SectionIssue::DuplicateSegment &&
               s.diagnostics[0].face == 2 && s.diagnostics[0].otherFace == 0;
    });

    run.run("Large reversed face order keeps canonical endpoint keys and winding", [&]
    {
        geometry::Mesh m;
        constexpr std::size_t count = 1501;
        for (std::size_t i = 0; i < count; ++i)
        {
            const auto x = static_cast<double>(i);
            m.addVertex({x, 0, 0});
            m.addVertex({x, 1, 0});
            m.addVertex({x, 0, 1});
        }
        for (auto i = count; i > 0; --i)
        {
            const auto a = 3 * (i - 1);
            m.addFace(a + 1, a, a + 2);
        }
        const auto s = cut(m, 0);
        if (!clean(s, count)) return false;
        for (std::size_t i = 0; i < count; ++i)
        {
            const auto& e = s.segments[i];
            if (e.face != count - i - 1 || e.from.key != SectionKey{3*i+1, 3*i+1} ||
                e.to.key != SectionKey{3*i, 3*i}) return false;
        }
        return true;
    });

    return run.finish();
}