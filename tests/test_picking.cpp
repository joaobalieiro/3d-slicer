#include <array>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <numbers>
#include <stdexcept>

#include "geometry/Picking.hpp"
#include "scene/Transform.hpp"

using slicer::geometry::Mesh;
using slicer::geometry::makePickRay;
using slicer::geometry::pickFace;
using slicer::math::identity;
using slicer::scene::Transform;

namespace
{
    /**
     * @brief Inserts a triangle parallel to the XY plane.
     *
     * @param mesh Destination mesh.
     * @param z Triangle depth in mm.
     * @param reverse Whether to reverse the face winding.
     */
    void addTriangle(
        Mesh& mesh,
        double z,
        bool reverse = false
    )
    {
        const auto a = mesh.addVertex({-1, -1, z});
        const auto b = mesh.addVertex({1, -1, z});
        const auto c = mesh.addVertex({0, 1, z});

        if (reverse)
        {
            mesh.addFace(a, c, b);
        }
        else
        {
            mesh.addFace(a, b, c);
        }
    }
}

/**
 * @brief Checks camera unprojection and front-facing mesh selection.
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
        const auto projection = slicer::math::perspective(
            std::numbers::pi / 2.0,
            1.0,
            1.0,
            9.0
        );

        const auto ray = makePickRay(
            0,
            0,
            identity(),
            projection
        );

        // =====================================================
        // CLOSEST FRONT-FACING TRIANGLE
        // =====================================================

        Mesh mesh;

        addTriangle(mesh, -7.0);
        addTriangle(mesh, -3.0);
        addTriangle(mesh, -2.0, true);

        const auto hit = pickFace(
            mesh,
            identity(),
            ray
        );

        record(
            "Closest front face wins regardless of insertion order",
            hit &&
            hit->faceIndex == 1 &&
            std::abs(hit->distance - 2.0) < 1e-12
        );

        // =====================================================
        // EMPTY-SPACE SELECTION
        // =====================================================

        const auto miss = makePickRay(
            0.8,
            0.8,
            identity(),
            projection
        );

        record(
            "Cursor outside the mesh",
            !pickFace(mesh, identity(), miss)
        );

        // =====================================================
        // CLIPPING AND BACK-FACE CULLING
        // =====================================================

        Mesh clipped;

        addTriangle(clipped, -0.5);
        addTriangle(clipped, -10.0);
        addTriangle(clipped, -2.0, true);

        record(
            "Reject clipped and back-facing triangles",
            !pickFace(clipped, identity(), ray)
        );

        // =====================================================
        // TRANSFORMED OBJECT
        // =====================================================

        Transform object;

        object.setPose({
            {2, 0, 0},
            slicer::math::Quaternion::fromAxisAngle(
                {0, 0, 1},
                std::numbers::pi / 2.0
            ),
            {0.25, 2, 2}
        });

        const auto view = slicer::math::lookAt(
            {2, 0, 0},
            {2, 0, -1},
            {0, 1, 0}
        );

        const auto moved = pickFace(
            mesh,
            object.inverseMatrix(),
            makePickRay(0, 0, view, projection)
        );

        record(
            "Transformed mesh preserves world hit distance",
            moved &&
            moved->faceIndex == 1 &&
            std::abs(moved->distance - 5.0) < 1e-12
        );

        // =====================================================
        // BROAD-PHASE INTERSECTION REGRESSION TESTS
        // =====================================================

        const auto bounds =
            slicer::geometry::boundingBox(mesh).value();

        const auto filtered = pickFace(
            mesh,
            identity(),
            ray,
            &bounds
        );

        // =====================================================
        // REFERENCE ALGORITHM EQUIVALENCE
        // =====================================================

        record(
            "Bounds preserve the nearest face and distance",
            hit &&
            filtered &&
            filtered->faceIndex == hit->faceIndex &&
            filtered->distance == hit->distance
        );

        record(
            "Bounds reject a ray outside the mesh",
            !pickFace(
                mesh,
                identity(),
                miss,
                &bounds
            )
        );

        // =====================================================
        // ZERO-THICKNESS BOUNDING BOX
        // =====================================================

        using slicer::geometry::PickRay;

        Mesh flat;

        addTriangle(flat, 0.0);

        const auto flatBox =
            slicer::geometry::boundingBox(flat).value();

        const auto cast =
            [&](const PickRay& r)
        {
            return pickFace(
                flat,
                identity(),
                r,
                &flatBox
            );
        };

        // =====================================================
        // PARALLEL RAY OUTSIDE A SLAB
        // =====================================================

        record(
            "Parallel outside the X slab",
            !cast({
                {2, 0, 1},
                {0, 0, -1},
                10
            })
        );

        // =====================================================
        // EXACT BOUNDARY CONTACT
        // =====================================================

        record(
            "Vertex contact on a flat box",
            cast({
                {-1, -1, 1},
                {0, 0, -1},
                10
            }).has_value()
        );

        // =====================================================
        // BOUNDING BOX FALSE POSITIVE
        // =====================================================

        // The cursor lies inside the projected bounding
        // rectangle but outside the triangle itself.
        //
        // The narrow phase must reject this candidate.
        record(
            "Inside the box footprint but outside the triangle",
            !cast({
                {0.9, 0.9, 1},
                {0, 0, -1},
                10
            })
        );

        // =====================================================
        // FAR-PLANE EXCLUSION
        // =====================================================

        record(
            "Far endpoint remains excluded",
            !cast({
                {0, 0, 1},
                {0, 0, -1},
                1
            })
        );

        // =====================================================
        // NEAR-PLANE INCLUSION
        // =====================================================

        record(
            "Near endpoint remains included",
            cast({
                {0, 0, 0},
                {0, 0, -1},
                1
            }).has_value()
        );

        // =====================================================
        // NON-UNIFORM OBJECT SCALING
        // =====================================================

        const auto movedFiltered = pickFace(
            mesh,
            object.inverseMatrix(),
            makePickRay(
                0,
                0,
                view,
                projection
            ),
            &bounds
        );

        record(
            "Non-uniform scaling preserves the world parameter",
            moved &&
            movedFiltered &&
            movedFiltered->faceIndex ==
                moved->faceIndex &&
            movedFiltered->distance ==
                moved->distance
        );

        // Store B, C, A but reference A, B, C in the first near face.
        Mesh sample;
        addTriangle(sample, -7.0);
        const auto b = sample.addVertex({6, 0, 0});
        const auto c = sample.addVertex({0, 6, 0});
        const auto a = sample.addVertex({0, 0, 0});
        const auto face = sample.addFace(a, b, c);
        sample.addFace(b, c, a); // Same depth, different weight order.
        addTriangle(sample, -5.0);

        const auto sampleBox = slicer::geometry::boundingBox(sample).value();
        const auto checkWeights = [&](
            double x, double y, std::array<double, 3> expected)
        {
            const PickRay r{{x, y, 10}, {0, 0, -1}, 20};
            const auto result = pickFace(sample, identity(), r, &sampleBox);
            if (!result || result->faceIndex != face)
            {
                return false;
            }

            const auto& w = result->weights;
            for (std::size_t k = 0; k < w.size(); ++k)
            {
                if (!std::isfinite(w[k]) || w[k] < 0.0 || w[k] > 1.0 ||
                    std::abs(w[k] - expected[k]) > 1e-12)
                {
                    return false;
                }
            }
            return std::abs(w[0] + w[1] + w[2] - 1.0) < 1e-12;
        };

        constexpr double third = 1.0 / 3.0;
        record("Centroid", checkWeights(2, 2, {third, third, third}));
        record("Edge AB", checkWeights(3, 0, {0.5, 0.5, 0}));
        record("Edge BC", checkWeights(3, 3, {0, 0.5, 0.5}));
        record("Edge CA", checkWeights(0, 3, {0.5, 0, 0.5}));
        record("Nearest face and tie at A", checkWeights(0, 0, {1, 0, 0}));
        record("Vertex B", checkWeights(6, 0, {0, 1, 0}));
        record("Vertex C", checkWeights(0, 6, {0, 0, 1}));
        record("Face index order", checkWeights(1, 2, {0.5, 1.0 / 6.0, third}));

        Mesh line;
        const auto start = line.addVertex({0, 0, 0});
        const auto middle = line.addVertex({1, 0, 0});
        const auto end = line.addVertex({2, 0, 0});
        line.addFace(start, middle, end);
        record(
            "Collinear vertices have no contact",
            !pickFace(line, identity(), {{1, 0, 1}, {0, 0, -1}, 2})
        );

        // Local (1, 2, 0) maps to (5, -2, 9). The front normal is -Y.
        Transform tilted({1, 1, 0});
        tilted.setPose({
            {4, -3, 7},
            slicer::math::Quaternion::fromAxisAngle(
                {1, 0, 0}, std::numbers::pi / 2.0
            ),
            {0.25, 2, 3}
        });

        const auto contact = pickFace(
            sample, tilted.inverseMatrix(), {{5, -12, 9}, {0, 1, 0}, 20}
        );
        record(
            "Pivot, rotation and non-uniform scale preserve contact weights",
            contact && contact->faceIndex == face &&
            std::abs(contact->distance - 10.0) < 1e-12 &&
            std::abs(contact->weights[0] - 0.5) < 1e-12 &&
            std::abs(contact->weights[1] - 1.0 / 6.0) < 1e-12 &&
            std::abs(contact->weights[2] - third) < 1e-12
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