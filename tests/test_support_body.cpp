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
        std::size_t n,
        std::size_t rings = 2)
    {
        const auto report = analyzeTopology(mesh);

        return mesh.vertexCount() == rings * n + 2 &&
               mesh.faceCount() == 2 * rings * n &&
               report.componentCount == 1 &&
               report.twoFaceEdgeCount == 3 * rings * n &&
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

    // =========================================================
    // COMPLETE SUPPORT PROFILE
    // =========================================================

    // Six rings at Z = 0, 1, 3, 9, 11 and 12 mm.
    const SupportProfile profile{
        3, 2, 1,
        1, 2, 2, 1,
        4
    };

    const auto build = [&](const SupportProfile& p)
    {
        return makeProfiledSupport(
            anchor,
            object,
            FixedBase{1, 2},
            p,
            scene
        );
    };

    runner.run("One closed component at several resolutions", [&]()
    {
        auto p = profile;

        for (std::size_t n : {3, 4, 7, 32, 257})
        {
            p.segments = n;

            if (!closed(build(p), n, 6))
            {
                return false;
            }
        }

        return true;
    });

    // =========================================================
    // INTERNAL CAP DETECTION
    // =========================================================

    runner.run("No horizontal caps at internal joints", [&]()
    {
        const auto m = build(profile);

        const auto& v = m.vertices();

        std::size_t caps = 0;

        for (const auto& f : m.faces())
        {
            const auto [i, j, k] = f.indices;

            const double z = v[i].z;

            if (z == v[j].z && z == v[k].z)
            {
                if (z != 0.0 &&
                    std::abs(z - 12.0) > 1e-12)
                {
                    return false;
                }

                ++caps;
            }
        }

        return caps == 2 * profile.segments;
    });

    // =========================================================
    // SECTION DIMENSIONS
    // =========================================================

    runner.run("All ring centers and radii follow the inclined axis", [&]()
    {
        const auto m = build(profile);

        const double heights[]{
            0, 1, 3, 9, 11, 12
        };

        const double radii[]{
            3, 3, 2, 2, 1, 1
        };

        for (std::size_t i = 0; i < profile.segments; ++i)
        {
            for (std::size_t j = 0; j < 6; ++j)
            {
                const auto& v =
                    m.vertices().at(2 + 6 * i + j);

                const double z = heights[j];

                const double r = std::hypot(
                    v.x - (1 + z / 4),
                    v.y - (2 + z / 3)
                );

                if (std::abs(v.z - z) > 1e-12 ||
                    std::abs(r - radii[j]) > 1e-12)
                {
                    return false;
                }
            }
        }

        return true;
    });

    // =========================================================
    // ANALYTICAL VOLUME
    // =========================================================

    runner.run("Vertical and inclined profiles have the same signed volume", [&]()
    {
        const auto vertical = makeProfiledSupport(
            anchor,
            object,
            ProjectedBase{},
            profile,
            scene
        );

        // Each square section has area 2*r*r.
        constexpr double expected = 308.0 / 3.0;

        return std::abs(
                   signedVolume(vertical) - expected
               ) < 1e-10 &&
               std::abs(
                   signedVolume(build(profile)) - expected
               ) < 1e-10;
    });

    // =========================================================
    // PARAMETER EDITING
    // =========================================================

    runner.run("Profile edit preserves anchor and imported mesh", [&]()
    {
        auto p = profile;

        p.footRadius = 4;
        p.tipRadius = 0.5;

        const auto m = build(p);

        const auto tip =
            anchor.worldPoint(object).value();

        return math::norm(
                   math::subtract(
                       m.vertices().at(1),
                       tip
                   )
               ) < 1e-12 &&
               part.vertexCount() == 3 &&
               part.faceCount() == 1;
    });

    // =========================================================
    // INVALID PARAMETERS
    // =========================================================

    runner.run("Reject incompatible radii and resolution", [&]()
    {
        const auto bad = [&](SupportProfile p)
        {
            return rejects<Invalid>([&]
            {
                (void)build(p);
            });
        };

        return bad({2, 2, 1, 1, 2, 2, 1, 8}) &&
               bad({3, 2, 2, 1, 2, 2, 1, 8}) &&
               bad({3, 2, 0, 1, 2, 2, 1, 8}) &&
               bad({3, 2, 1, 1, 2, 2, 1, 2}) &&
               bad({
                   Limits::infinity(),
                   2, 1, 1, 2, 2, 1, 8
               });
    });

    runner.run("Reject zero, negative and non-finite heights", [&]()
    {
        auto p = profile;

        for (double h : {
                 0.0,
                 -1.0,
                 Limits::quiet_NaN(),
                 Limits::infinity()
             })
        {
            p.tipHeight = h;

            if (!rejects<Invalid>([&]
                {
                    (void)build(p);
                }))
            {
                return false;
            }
        }

        return true;
    });

    runner.run("No shaft space or rounded-away transition", [&]()
    {
        auto p = profile;

        p.footHeight = 7;

        if (!rejects<Invalid>([&]
            {
                (void)build(p);
            }))
        {
            return false;
        }

        p = profile;

        p.footTaperHeight = (Limits::min)();

        return rejects<Invalid>([&]
        {
            (void)build(p);
        });
    });

    // =========================================================
    // REVERSIBLE INVALIDATION
    // =========================================================

    runner.run("Lowering then restoring a part recovers the support", [&]()
    {
        auto moved = object;

        auto pose = moved.transform().pose();

        pose.translation.z = -8;

        moved.setPose(pose);

        const auto generate = [&]
        {
            return makeProfiledSupport(
                anchor,
                moved,
                ProjectedBase{},
                profile,
                scene
            );
        };

        const bool rejected = rejects<Invalid>([&]
        {
            (void)generate();
        });

        moved.reset();

        return rejected &&
               closed(generate(), 4, 6);
    });

    // =========================================================
    // INTERMEDIATE RING OUTSIDE THE BUILD VOLUME
    // =========================================================

    runner.run("Intermediate ring outside despite both ends fitting", [&]()
    {
        auto moved = object;

        auto pose = moved.transform().pose();

        pose.translation.x = 11;

        moved.setPose(pose);

        return rejects<std::out_of_range>([&]
        {
            (void)makeProfiledSupport(
                anchor,
                moved,
                FixedBase{13, 0},
                profile,
                scene
            );
        });
    });

    // =========================================================
    // RING ORDER AND CAPACITY
    // =========================================================

    runner.run("Reject repeated ring height and ambiguous axial sections", [&]()
    {
        const ProfileRing rings[]{
            {{0, 0, 0}, 2},
            {{0, 0, 1}, 1},
            {{0, 0, 1}, 1}
        };

        return rejects<Invalid>([&]
        {
            (void)makeRingMesh(rings, 8, bed);
        }) &&
        rejects<Invalid>([&]
        {
            (void)makeRingMesh(rings, 8, axial);
        });
    });

    runner.run("Six-ring count cannot overflow", [&]()
    {
        auto p = profile;

        p.segments =
            (std::numeric_limits<std::size_t>::max)();

        return rejects<std::length_error>([&]
        {
            (void)build(p);
        });
    });

    // =========================================================
    // ARTICULATED SUPPORT GEOMETRY
    // =========================================================

    runner.run(
        "Two joints keep a closed mesh and preserve volume",
        [&]
        {
            auto p = profile;

            p.bends = {
                {-3, 4, 4},
                {6, -1, 8}
            };

            const auto m = build(p);

            return closed(m, p.segments, 8) &&
                   std::abs(
                       signedVolume(m) -
                       signedVolume(build(profile))
                   ) < 1e-9;
        }
    );

    runner.run(
        "Reject reversed or duplicate joints and taper intrusion",
        [&]
        {
            auto p = profile;

            const auto bad = [&](double z)
            {
                p.bends = {
                    {0, 0, 5},
                    {0, 1, z}
                };

                return rejects<Invalid>([&]
                {
                    (void)build(p);
                });
            };

            return bad(4) &&
                   bad(5) &&
                   bad(9) &&
                   bad(
                       std::numeric_limits<double>::quiet_NaN()
                   );
        }
    );

    return runner.finish();
}