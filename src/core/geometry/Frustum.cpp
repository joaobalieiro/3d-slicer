#include "Frustum.hpp"
#include "MeshGeometry.hpp"

#include <cmath>
#include <numbers>
#include <stdexcept>

namespace slicer::geometry
{
    namespace
    {
        using math::Vector3;

        bool finitePoint(Vector3 p)
        {
            return std::isfinite(p.x) &&
                   std::isfinite(p.y) &&
                   std::isfinite(p.z);
        }
    }

    Mesh makeFrustum(
        Vector3 base,
        Vector3 top,
        FrustumProfile profile,
        RingPlane plane)
    {
        // =====================================================
        // INPUT VALIDATION
        // =====================================================

        const auto [r0, r1, n] = profile;

        if (!finitePoint(base) ||
            !finitePoint(top) ||
            !std::isfinite(r0) ||
            !std::isfinite(r1) ||
            r0 <= 0 ||
            r1 <= 0 ||
            n < 3)
        {
            throw std::invalid_argument(
                "Invalid frustum parameters."
            );
        }

        const auto delta = math::subtract(top, base);

        if (!finitePoint(delta) ||
            !std::isfinite(math::norm(delta)))
        {
            throw std::overflow_error(
                "Unrepresentable axis."
            );
        }

        const auto direction = math::normalize(delta);

        if (!direction)
        {
            throw std::invalid_argument(
                "Coincident cap centers."
            );
        }

        // =====================================================
        // SECTION ORIENTATION
        // =====================================================

        Vector3 normal = *direction;

        if (plane == RingPlane::ParallelToBed)
        {
            if (top.z <= base.z)
            {
                throw std::invalid_argument(
                    "Expected positive bed height."
                );
            }

            normal = {0, 0, 1};
        }
        else if (plane != RingPlane::NormalToAxis)
        {
            throw std::invalid_argument(
                "Invalid ring plane."
            );
        }

        // =====================================================
        // STABLE ORTHONORMAL FRAME
        // =====================================================

        // Avoid crossing nearly parallel vectors.
        // The selected helper gives a cross product
        // of length at least 0.6 for a unit normal.
        const auto helper = std::abs(normal.x) < 0.8
            ? Vector3{1, 0, 0}
            : Vector3{0, 1, 0};

        const auto v = math::normalize(
            math::cross(normal, helper)
        ).value();

        const auto u = math::cross(v, normal);

        // =====================================================
        // CAPACITY VALIDATION
        // =====================================================

        Mesh mesh;

        if (n > mesh.faces().max_size() / 4 ||
            n > (mesh.vertices().max_size() - 2) / 2)
        {
            throw std::length_error(
                "Frustum exceeds mesh capacity."
            );
        }

        mesh.reserveFaces(4 * n);

        // =====================================================
        // CAP CENTERS
        // =====================================================

        const auto bottom = mesh.addVertex(base);
        const auto end = mesh.addVertex(top);

        // =====================================================
        // RING VERTICES
        // =====================================================

        const auto ringPoint = [&](
            Vector3 center,
            Vector3 radial,
            double r)
        {
            const auto p = math::add(
                center,
                math::scale(radial, r)
            );

            if (!finitePoint(p))
            {
                throw std::overflow_error(
                    "Unrepresentable ring vertex."
                );
            }

            mesh.addVertex(p);
        };

        // Interleave the two rings.
        // Reuse the first pair at the seam.
        const double step =
            2.0 * std::numbers::pi /
            static_cast<double>(n);

        for (std::size_t i = 0; i < n; ++i)
        {
            const double angle =
                step * static_cast<double>(i);

            const auto radial = math::add(
                math::scale(u, std::cos(angle)),
                math::scale(v, std::sin(angle))
            );

            ringPoint(base, radial, r0);
            ringPoint(top, radial, r1);
        }

        // =====================================================
        // FACE VALIDATION
        // =====================================================

        // Test actual rounded vertices, including tiny
        // rings far from the coordinate origin.
        const auto face = [&](
            VertexIndex a,
            VertexIndex b,
            VertexIndex c,
            Vector3 outward)
        {
            const auto index = mesh.addFace(a, b, c);

            const auto unit = faceUnitNormal(
                mesh,
                index
            );

            if (!unit ||
                !(math::dot(*unit, outward) > 0.0))
            {
                throw std::domain_error(
                    "Collapsed or reversed frustum face."
                );
            }
        };

        // =====================================================
        // TRIANGULATION AND CLOSED CAPS
        // =====================================================

        for (std::size_t i = 0; i < n; ++i)
        {
            const auto a = 2 + 2 * i;

            const auto b =
                2 + 2 * ((i + 1) % n);

            const auto radial = math::normalize(
                math::subtract(
                    mesh.vertices()[a],
                    base
                )
            );

            if (!radial)
            {
                throw std::domain_error(
                    "Collapsed ring radius."
                );
            }

            // Bottom cap.
            face(
                bottom,
                b,
                a,
                math::scale(normal, -1.0)
            );

            // Top cap.
            face(
                end,
                a + 1,
                b + 1,
                normal
            );

            // First lateral triangle.
            face(
                a,
                b,
                b + 1,
                *radial
            );

            // Second lateral triangle.
            face(
                a,
                b + 1,
                a + 1,
                *radial
            );
        }

        return mesh;
    }
}