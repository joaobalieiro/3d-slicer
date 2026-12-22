#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>

#include "ImportTestSupport.hpp"
#include "geometry/MeshTopology.hpp"
#include "scene/SupportBody.hpp"

namespace
{
    using namespace slicer;
    using namespace slicer::geometry;

    // =========================================================
    // TOPOLOGICAL VALIDATION
    // =========================================================

    bool closed(
        const Mesh& mesh,
        std::size_t n)
    {
        const auto report = analyzeTopology(mesh);

        return mesh.vertexCount() == 2 * n + 2 &&
               mesh.faceCount() == 4 * n &&
               report.componentCount == 1 &&
               report.twoFaceEdgeCount == 6 * n &&
               report.boundaryEdgeCount == 0 &&
               report.nonManifoldEdgeCount == 0 &&
               report.inconsistentWindingEdgeCount == 0 &&
               countDegenerateFaces(mesh, 0.0) == 0;
    }

    // =========================================================
    // SIGNED VOLUME
    // =========================================================

    // Signed tetrahedra relative to a nearby reference point.
    double signedVolume(const Mesh& mesh)
    {
        const auto& v = mesh.vertices();

        double sum = 0;

        for (const auto& face : mesh.faces())
        {
            const auto [i, j, k] = face.indices;

            const auto a = math::subtract(
                v[i],
                v.front()
            );

            const auto b = math::subtract(
                v[j],
                v.front()
            );

            const auto c = math::subtract(
                v[k],
                v.front()
            );

            sum += math::dot(
                a,
                math::cross(b, c)
            );
        }

        return sum / 6.0;
    }

    // =========================================================
    // EXCEPTION VALIDATION
    // =========================================================

    template<class Error, class Operation>
    bool rejects(Operation operation)
    {
        try
        {
            operation();
        }
        catch (const Error&)
        {
            return true;
        }

        return false;
    }
}

int main()
{
    using namespace slicer;
    using namespace slicer::geometry;
    using namespace slicer::scene;

    using Limits = std::numeric_limits<double>;
    using Invalid = std::invalid_argument;

    tests::TestRunner runner;

    constexpr auto axial = RingPlane::NormalToAxis;
    constexpr auto bed = RingPlane::ParallelToBed;

    const math::Vector3 a{1, 2, 0};
    const math::Vector3 b{4, 6, 12};

    const FrustumProfile taper{2, 1, 4};

    // =========================================================
    // RADIAL RESOLUTION AND TOPOLOGY
    // =========================================================

    runner.run("Closed rings at several resolutions", [&]()
    {
        for (std::size_t n : {3, 4, 7, 32, 257})
        {
            if (!closed(
                    makeFrustum(a, b, {2, 1, n}, bed),
                    n
                ))
            {
                return false;
            }
        }

        return true;
    });

    // =========================================================
    // ANALYTICAL VOLUMES
    // =========================================================

    runner.run("Vertical cylinder has the polygonal volume", [&]()
    {
        const auto m = makeFrustum(
            {},
            {0, 0, 10},
            {2, 2, 8},
            bed
        );

        const double expected =
            8.0 * 0.5 * 4.0 *
            std::sin(std::numbers::pi / 4.0) *
            10.0;

        return closed(m, 8) &&
               std::abs(
                   signedVolume(m) - expected
               ) < 1e-10;
    });

    runner.run("Oblique frustum uses vertical height", [&]()
    {
        const auto m = makeFrustum(
            a,
            b,
            taper,
            bed
        );

        const auto box = boundingBox(m).value();

        return box.minimum.z == 0 &&
               box.maximum.z == 12 &&
               std::abs(
                   signedVolume(m) - 56.0
               ) < 1e-10;
    });

    runner.run("Normal sections use axis length", [&]()
    {
        const auto m = makeFrustum(
            a,
            b,
            taper,
            axial
        );

        return closed(m, 4) &&
               std::abs(
                   signedVolume(m) - 182.0 / 3.0
               ) < 1e-10;
    });

    // =========================================================
    // ORIENTATION AND NORMALS
    // =========================================================

    runner.run("Nearly parallel helper and reversed axis", [&]()
    {
        return closed(
                   makeFrustum(
                       {},
                       {10, 1e-14, 0},
                       taper,
                       axial
                   ),
                   4
               ) &&
               closed(
                   makeFrustum(b, a, taper, axial),
                   4
               );
    });

    runner.run("Cap normals point outward", [&]()
    {
        const auto m = makeFrustum(
            a,
            b,
            taper,
            bed
        );

        return faceUnitNormal(m, 0).value().z < -0.999999 &&
               faceUnitNormal(m, 1).value().z > 0.999999;
    });

    // =========================================================
    // INVALID INPUTS
    // =========================================================

    runner.run("Zero length and zero bed height", [&]()
    {
        return rejects<Invalid>([&]
        {
            (void)makeFrustum(a, a, taper, axial);
        }) &&
        rejects<Invalid>([&]
        {
            (void)makeFrustum({}, a, taper, bed);
        });
    });

    runner.run("Invalid radii and radial resolution", [&]()
    {
        const auto bad = [&](FrustumProfile p)
        {
            return rejects<Invalid>([&]
            {
                (void)makeFrustum(a, b, p, bed);
            });
        };

        return bad({0, 1, 8}) &&
               bad({1, -1, 8}) &&
               bad({1, 1, 2}) &&
               bad({Limits::quiet_NaN(), 1, 8}) &&
               bad({1, Limits::infinity(), 8});
    });

    // =========================================================
    // CAPACITY AND NUMERICAL EXTREMES
    // =========================================================

    runner.run("Capacity checked before multiplication", [&]()
    {
        return rejects<std::length_error>([&]
        {
            const auto n =
                (std::numeric_limits<std::size_t>::max)();

            (void)makeFrustum(
                a,
                b,
                {1, 1, n},
                bed
            );
        });
    });

    runner.run("Collapsed ring at a large offset", [&]()
    {
        return rejects<std::domain_error>([&]
        {
            (void)makeFrustum(
                {1e20, 1e20, 0},
                {1e20, 1e20, 1},
                taper,
                bed
            );
        });
    });

    runner.run("Axis subtraction overflow", [&]()
    {
        return rejects<std::overflow_error>([&]
        {
            const double h = (Limits::max)();

            (void)makeFrustum(
                {-h, 0, 0},
                {h, 0, 1},
                taper,
                axial
            );
        });
    });

    // =========================================================
    // INTEGRATION WITH THE SCENE
    // =========================================================

    Mesh part;

    part.addVertex({0, 0, 12});
    part.addVertex({12, 0, 12});
    part.addVertex({0, 12, 12});

    part.addFace(0, 1, 2);

    const ObjectState object(
        part,
        boundingBox(part).value()
    );

    const auto anchor = SupportAnchor::pick(
        object,
        {{4, 6, 20}, {0, 0, -1}, 30}
    ).value();

    SceneState scene;

    scene.applyPrintVolume({32, 32, 20});

    runner.run("Fixed base keeps the entire lower ring on the bed", [&]()
    {
        const auto m = makeSupportBody(
            anchor,
            object,
            FixedBase{1, 2},
            taper,
            scene
        );

        for (const auto& p : m.vertices())
        {
            if (p.z != 0 &&
                std::abs(p.z - 12.0) > 1e-12)
            {
                return false;
            }
        }

        return closed(m, 4) &&
               std::abs(
                   signedVolume(m) - 56.0
               ) < 1e-10 &&
               part.vertexCount() == 3 &&
               part.faceCount() == 1;
    });

    runner.run("Projected base follows a moved contact", [&]()
    {
        auto moved = object;

        auto pose = moved.transform().pose();

        pose.translation = {1, 2, 3};

        moved.setPose(pose);

        const auto m = makeSupportBody(
            anchor,
            moved,
            ProjectedBase{},
            taper,
            scene
        );

        const auto box = boundingBox(m).value();

        return std::abs(
                   box.minimum.x - 3
               ) < 1e-12 &&
               std::abs(
                   box.maximum.y - 10
               ) < 1e-12 &&
               std::abs(
                   box.maximum.z - 15
               ) < 1e-12;
    });

    runner.run("Missing plate or protruding footprint", [&]()
    {
        return rejects<Invalid>([&]
        {
            (void)makeSupportBody(
                anchor,
                object,
                ProjectedBase{},
                taper,
                SceneState{}
            );
        }) &&
        rejects<Invalid>([&]
        {
            (void)makeSupportBody(
                anchor,
                object,
                FixedBase{15, 0},
                taper,
                scene
            );
        });
    });

    runner.run("Upper ring protrudes despite a valid center", [&]()
    {
        return rejects<std::out_of_range>([&]
        {
            (void)makeSupportBody(
                anchor,
                object,
                FixedBase{0, 0},
                {1, 11, 8},
                scene
            );
        });
    });

    return runner.finish();
}