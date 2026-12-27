#include "ImportTestSupport.hpp"
#include "geometry/MeshPrimitives.hpp"
#include "slicing/MeshSection.hpp"

#include <limits>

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

    return run.finish();
}