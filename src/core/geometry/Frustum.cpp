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
        const ProfileRing rings[]{
            {base, profile.baseRadius},
            {top, profile.topRadius}
        };

        return makeRingMesh(
            rings,
            profile.segments,
            plane
        );
    }

    Mesh makeRingMesh(
        std::span<const ProfileRing> rings,
        std::size_t n,
        RingPlane plane,
        std::optional<math::Vector3> apex)
    {
        // =====================================================
        // PROFILE VALIDATION
        // =====================================================

        const auto k = rings.size();

        if (k < 2 ||
            n < 3 ||
            (plane == RingPlane::NormalToAxis && k != 2))
        {
            throw std::invalid_argument(
                "Invalid ring or segment count."
            );
        }

        for (std::size_t j = 0; j < k; ++j)
        {
            const auto& ring = rings[j];

            if (!finitePoint(ring.center) ||
                !std::isfinite(ring.radius) ||
                ring.radius <= 0.0)
            {
                throw std::invalid_argument(
                    "Invalid ring geometry."
                );
            }

            if (j > 0 &&
                plane == RingPlane::ParallelToBed &&
                ring.center.z <= rings[j - 1].center.z)
            {
                throw std::invalid_argument(
                    "Ring heights must increase."
                );
            }
        }

        const auto base = rings.front().center;
        const auto top = rings.back().center;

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
        else if (plane == RingPlane::Mitered)
        {
            const auto first = math::normalize(
                math::subtract(rings[1].center, base)
            );
            if (!first)
            {
                throw std::invalid_argument("Invalid first segment.");
            }
            normal = *first;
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

        if (n > mesh.faces().max_size() / 2 / k ||
            n > (mesh.vertices().max_size() - 2) / k)
        {
            throw std::length_error(
                "Ring mesh exceeds capacity."
            );
        }

        mesh.reserveFaces(2 * k * n);

        // =====================================================
        // CAP CENTERS
        // =====================================================

        const auto bottom = mesh.addVertex(base);
        if (apex && (!finitePoint(*apex) ||
            !(math::dot(math::subtract(*apex, top), math::subtract(top, rings[k - 2].center)) > 0)))
        {
            throw std::invalid_argument("Invalid terminal apex.");
        }
        const auto end = mesh.addVertex(apex.value_or(top));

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

        auto topNormal = normal;

        // Store all rings for each angle.
        // Wrap to the first column at the seam.
        const double step =
            2.0 * std::numbers::pi /
            static_cast<double>(n);

        for (std::size_t i = 0; i < n; ++i)
        {
            const double angle =
                step * static_cast<double>(i);

            auto radial = math::add(
                math::scale(u, std::cos(angle)),
                math::scale(v, std::sin(angle))
            );

            auto axis = normal;
            for (std::size_t j = 0; j < k; ++j)
            {
                const auto& ring = rings[j];
                auto offset = radial;

                if (plane == RingPlane::Mitered && j && j + 1 < k)
                {
                    const auto next = math::normalize(
                        math::subtract(rings[j + 1].center, ring.center)
                    );
                    const auto mid = next
                        ? math::normalize(math::add(axis, *next))
                        : std::nullopt;

                    if (!mid || !(math::dot(axis, *mid) > 0))
                    {
                        throw std::domain_error("Collapsed shaft turn.");
                    }

                    // Intersect the incoming generator with the
                    // bisector plane. Reflect its radial direction
                    // to keep the outgoing polygon in phase.
                    const double d = math::dot(radial, *mid);
                    offset = math::subtract(radial, math::scale(
                        axis, d / math::dot(axis, *mid)
                    ));
                    radial = math::subtract(radial, math::scale(*mid, 2 * d));
                    axis = *next;
                    topNormal = axis;
                }

                ringPoint(ring.center, offset, ring.radius);
            }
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
            const auto a = 2 + k * i;

            const auto b =
                2 + k * ((i + 1) % n);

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
                a + k - 1,
                b + k - 1,
                topNormal
            );

            // Adjacent bands share a ring,
            // never an internal cap.
            for (std::size_t j = 0; j + 1 < k; ++j)
            {
                const auto left = a + j;
                const auto right = b + j;

                const auto radial = math::normalize(
                    math::subtract(
                        mesh.vertices()[left],
                        rings[j].center
                    )
                );

                if (!radial)
                {
                    throw std::domain_error(
                        "Collapsed ring radius."
                    );
                }

                // First lateral triangle.
                face(
                    left,
                    right,
                    right + 1,
                    *radial
                );

                // Second lateral triangle.
                face(
                    left,
                    right + 1,
                    left + 1,
                    *radial
                );
            }
        }

        return mesh;
    }
}