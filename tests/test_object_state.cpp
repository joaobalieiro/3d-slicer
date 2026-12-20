#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <numbers>
#include <stdexcept>

#include "geometry/MeshPrimitives.hpp"
#include "scene/ObjectState.hpp"
#include "scene/Placement.hpp"
#include "scene/PrintVolume.hpp"

using slicer::geometry::AABB;
using slicer::geometry::Mesh;
using slicer::geometry::boundingBox;
using slicer::math::Quaternion;
using slicer::math::Vector3;
using slicer::scene::ObjectState;

namespace
{
    // Absolute tolerance in mm for the selected test geometry.
    bool matches(const Vector3& a, const Vector3& b)
    {
        return slicer::math::norm(
            slicer::math::subtract(a, b)
        ) <= 1e-12;
    }

    bool matchesBox(
        const AABB& box,
        const Vector3& low,
        const Vector3& high
    )
    {
        return matches(box.minimum, low) &&
               matches(box.maximum, high);
    }
}

/**
 * @brief Checks tight bounds, cache updates and failed pose transactions.
 */
int main()
{
    int total = 0;
    int failures = 0;

    const auto record = [&](const char* name, bool passed)
    {
        ++total;
        failures += !passed;

        auto& output = passed ? std::cout : std::cerr;

        output << (passed ? "[PASS] " : "[FAIL] ")
               << name << '\n';
    };

    try
    {
        // =====================================================
        // CUBE TRANSFORMATION
        // =====================================================

        const auto cube = slicer::geometry::makeCube(4.0);

        // The limits are full spans around XY and a height above Z = 0.
        {
            using slicer::scene::PrintVolume;
            const PrintVolume volume({4, 6, 4});
            ObjectState sample(cube, *boundingBox(cube));
            const auto inspect = [&]()
            {
                return volume.check(sample.surfaceBounds().value());
            };
            record("Centered cube crosses the bed", inspect().belowBed);

            auto pose = sample.transform().pose();
            pose.translation.z = 2;
            sample.setPose(pose);
            record("Contact with bed, roof and X walls", inspect().inside());

            for (const double sign : {-1.0, 1.0})
            {
                pose.translation = {sign * 0.001, sign * 1.001, 2};
                sample.setPose(pose);
                const auto check = inspect();
                record(
                    sign < 0 ? "Negative XY overflow" : "Positive XY overflow",
                    check.outsideX && check.outsideY &&
                    !check.aboveTop && !check.belowBed
                );
            }

            pose.translation = {0, 0, 2.001};
            sample.setPose(pose);
            record("Above print height", inspect().aboveTop && !inspect().belowBed);
            pose.translation.z = 1.999;
            sample.setPose(pose);
            record("Below bed", inspect().belowBed && !inspect().aboveTop);
            pose.translation.z = 2;
            sample.setPose(pose);
            record("Re-entry clears violations", inspect().inside());

            pose.rotation = Quaternion::fromAxisAngle(
                {0, 0, 1}, std::numbers::pi / 4
            );
            sample.setPose(pose);
            record("Rotated corner exceeds X only", inspect().outsideX && !inspect().outsideY);
            pose.rotation = {};
            pose.scale = {1, 2, 1};
            sample.setPose(pose);
            record("Nonuniform scale crosses Y", !inspect().outsideX && inspect().outsideY);

            record(
                "Contact tolerates arithmetic noise",
                volume.check({{-2, -3, -2.85e-14}, {2, 3, 4.0 + 2.85e-14}}).inside()
            );
            record(
                "Small real penetration is detected",
                volume.check({{-2, -3, -1.0e-8}, {2, 3, 4}}).belowBed
            );

            const auto rejects = [](const Vector3& size)
            {
                try
                {
                    (void)PrintVolume(size);
                    return false;
                }
                catch (const std::invalid_argument&)
                {
                    return true;
                }
            };
            record("Zero width rejected", rejects({0, 2, 3}));
            record("Negative depth rejected", rejects({1, -2, 3}));
            record("Infinite height rejected",
                   rejects({1, 2, std::numeric_limits<double>::infinity()}));
            record("NaN width rejected",
                   rejects({std::numeric_limits<double>::quiet_NaN(), 2, 3}));
        }

        // Keep the original camera and picking bounds distinct from the
        // surface. The first stored vertex is deliberately unreferenced.
        {
            Mesh loose;
            loose.addVertex({600, 900, -12});
            ObjectState pointCloud(loose, *boundingBox(loose));
            record("No faces means no printable bounds", !pointCloud.surfaceBounds());

            Mesh indexed;
            indexed.addVertex({600, 900, -12});
            indexed.addVertex({-1, -1, 0});
            indexed.addVertex({1, -1, 0});
            indexed.addVertex({0, 1, 0});
            indexed.addFace(1, 2, 3);
            ObjectState surface(indexed, *boundingBox(indexed));
            const slicer::scene::PrintVolume limits({2, 2, 10});
            record("Unused vertex excluded only from print checks",
                   limits.check(surface.surfaceBounds().value()).inside() &&
                   surface.worldBounds().maximum.x == 600);

            auto candidate = surface;
            auto pose = candidate.transform().pose();
            pose.rotation = Quaternion::fromEuler({0.37, 0.25, 1.2});
            candidate.setPose(pose);
            pose.translation = {3, -4, 7};
            candidate.setPose(pose);
            const auto& matrix = candidate.transform().modelMatrix();
            const auto first = slicer::math::transformPoint(matrix, indexed.vertices()[1]);
            AABB expected{first, first};
            expected.include(slicer::math::transformPoint(matrix, indexed.vertices()[2]));
            expected.include(slicer::math::transformPoint(matrix, indexed.vertices()[3]));
            record("Surface cache agrees with transformed face vertices",
                   matchesBox(candidate.surfaceBounds().value(), expected.minimum, expected.maximum));
            record("Preview leaves original bounds untouched",
                   limits.check(surface.surfaceBounds().value()).inside());

            pose.scale.x = 0;
            bool rejected = false;
            try
            {
                candidate.setPose(pose);
            }
            catch (const std::invalid_argument&)
            {
                rejected = true;
            }
            record("Rejected edit preserves surface bounds",
                   rejected && matchesBox(candidate.surfaceBounds().value(),
                                          expected.minimum, expected.maximum));
            candidate.reset();
            record("Reset restores printable bounds",
                   limits.check(candidate.surfaceBounds().value()).inside());
        }

        ObjectState object(
            cube,
            boundingBox(cube).value()
        );

        auto pose = object.transform().pose();

        pose.scale = {2, 1, 0.5};
        pose.translation = {5, -1, 2};

        object.setPose(pose);

        record(
            "Scaled and translated cube",
            matchesBox(
                object.worldBounds(),
                {1, -3, 1},
                {9, 1, 3}
            )
        );

        // =====================================================
        // TRANSACTIONAL FAILURE
        // =====================================================

        const auto previous =
            object.transform().modelMatrix();

        pose.scale.x =
            std::numeric_limits<double>::max() / 3.0;

        bool rejected = false;

        try
        {
            object.setPose(pose);
        }
        catch (const std::overflow_error&)
        {
            rejected = true;
        }

        record(
            "Overflow preserves the pose and bounds",
            rejected &&
            object.transform().modelMatrix().elements() ==
                previous.elements() &&
            matchesBox(
                object.worldBounds(),
                {1, -3, 1},
                {9, 1, 3}
            )
        );

        // =====================================================
        // ASYMMETRIC MESH AND UNREFERENCED VERTEX
        // =====================================================

        Mesh mesh;

        mesh.addVertex({0, 0, 0});
        mesh.addVertex({4, 0, 0});
        mesh.addVertex({0, 2, 0});

        // This unreferenced vertex defines the maximum Z coordinate.
        mesh.addVertex({2, 1, 3});

        mesh.addFace(0, 1, 2);

        ObjectState part(
            mesh,
            boundingBox(mesh).value()
        );

        auto edit = part.transform().pose();

        edit.rotation = Quaternion::fromAxisAngle(
            {0, 0, 1},
            std::numbers::pi / 4.0
        );

        part.setPose(edit);

        const double r = std::sqrt(0.5);

        // =====================================================
        // AFFINE EVALUATOR REGRESSION TESTS
        // =====================================================

        {
            using namespace slicer::scene;

            const auto& transform =
                part.transform();

            const auto& matrix =
                transform.modelMatrix();

            const AffineMap map(transform);

            bool equivalent = true;

            // Compare the optimized affine evaluator against
            // the existing homogeneous transformation methods.
            //
            // Both point and direction semantics must remain
            // consistent with the reference implementation.
            for (const auto& vertex : mesh.vertices())
            {
                equivalent =
                    equivalent &&
                    matches(
                        map.point(vertex),
                        slicer::math::transformPoint(
                            matrix,
                            vertex
                        )
                    ) &&
                    matches(
                        map.direction(vertex),
                        slicer::math::transformDirection(
                            matrix,
                            vertex
                        )
                    );
            }

            record(
                "Affine map matches reference",
                equivalent
            );

            // =================================================
            // ROTATED HORIZONTAL PLACEMENT
            // =================================================

            const auto centered =
                makePlacementPose(
                    mesh,
                    transform,
                    Placement::CenterXY
                );

            record(
                "Center rotated surface without changing Z",
                matches(
                    centered.translation,
                    {-2, r - 1, 0}
                )
            );

            // =================================================
            // UNREFERENCED VERTEX EXCLUSION
            // =================================================

            // Rotate the original surface by 180 degrees
            // around the world X axis.
            //
            // The unused vertex becomes the lowest stored
            // vertex but must not determine surface placement.
            auto flipped = transform;

            auto poseToFlip = flipped.pose();

            poseToFlip.rotation =
                Quaternion::fromAxisAngle(
                    {1, 0, 0},
                    std::numbers::pi
                );

            flipped.setPose(poseToFlip);

            const auto placed =
                makePlacementPose(
                    mesh,
                    flipped,
                    Placement::DropToBed
                );

            record(
                "Placement ignores the unused vertex",
                std::abs(
                    placed.translation.z + 3.0
                ) <= 1e-12
            );
        }

        record(
            "Tight rotated bounds include unreferenced vertices",
            matches(part.transform().pivot(), {2, 1, 1.5}) &&
            matchesBox(
                part.worldBounds(),
                {2 - 3 * r, 1 - 3 * r, 0},
                {2 + 3 * r, 1 + r, 3}
            )
        );

        // =====================================================
        // ABSOLUTE TRANSLATION AND CACHE REUSE
        // =====================================================

        edit.translation = {10, -2, 1};

        part.setPose(edit);
        part.setPose(edit);

        record(
            "Repeated absolute translation does not accumulate",
            matchesBox(
                part.worldBounds(),
                {12 - 3 * r, -1 - 3 * r, 1},
                {12 + 3 * r, -1 + r, 4}
            )
        );

        // =====================================================
        // ORIGINAL GEOMETRY PRESERVATION
        // =====================================================

        part.reset();

        record(
            "Reset preserves original geometry",
            matchesBox(
                part.worldBounds(),
                {0, 0, 0},
                {4, 2, 3}
            ) &&
            matches(mesh.vertices()[1], {4, 0, 0}) &&
            matches(mesh.vertices()[3], {2, 1, 3})
        );
    }
    catch (const std::exception& error)
    {
        std::cerr << "[FAIL] Unexpected exception: "
                  << error.what() << '\n';

        return EXIT_FAILURE;
    }

    std::cout << "\nTotal tests: " << total << '\n';
    std::cout << "Passed: " << total - failures << '\n';
    std::cout << "Failed: " << failures << '\n';

    return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}