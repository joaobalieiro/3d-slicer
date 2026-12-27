#include "MeshSection.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <stdexcept>

namespace slicer::slicing
{
    MeshSection sectionMesh(
        const SliceSolid& solid,
        double z
    )
    {
        if (
            !solid.mesh ||
            !solid.mesh->faceCount() ||
            !std::isfinite(z)
        )
        {
            throw std::invalid_argument(
                "Expected a mesh with faces and finite Z."
            );
        }

        const auto& mesh = *solid.mesh;

        const auto& v = mesh.vertices();

        MeshSection result{
            solid.origin,
            z
        };

        // =====================================================
        // EDGE-PLANE INTERSECTION
        // =====================================================

        // Both incident faces evaluate the same edge
        // in the same order.
        const auto hit = [&](
            std::size_t low,
            std::size_t high
        ) -> std::optional<SectionPoint>
        {
            const auto& a = v[low];
            const auto& b = v[high];

            if (z == a.z)
            {
                return SectionPoint{
                    a.x,
                    a.y,
                    {low, low}
                };
            }

            // Start at the nearer end to preserve
            // small distances near b.
            const double left = z - a.z;
            const double right = b.z - z;
            const double dz = b.z - a.z;

            if (!std::isfinite(dz))
            {
                return std::nullopt;
            }

            const bool first = left <= right;

            const double t =
                (first ? left : right) / dz;

            if (!(t > 0.0))
            {
                return std::nullopt;
            }

            const auto& p = first ? a : b;
            const auto& q = first ? b : a;

            return SectionPoint{
                std::lerp(p.x, q.x, t),
                std::lerp(p.y, q.y, t),
                {low, high}
            };
        };

        // =====================================================
        // CANDIDATE SEGMENTS
        // =====================================================

        struct Candidate
        {
            SectionSegment segment;
            bool removed = false;
        };

        std::map<
            std::array<SectionKey, 2>,
            Candidate
        > pending;

        // =====================================================
        // TRIANGLE TRAVERSAL
        // =====================================================

        for (
            std::size_t f = 0;
            f < mesh.faceCount();
            ++f
        )
        {
            const auto& ids =
                mesh.faces()[f].indices;

            std::optional<SectionPoint> from;
            std::optional<SectionPoint> to;

            bool crosses = false;

            for (std::size_t i = 0; i < 3; ++i)
            {
                const auto a = ids[i];

                const auto b =
                    ids[(i + 1) % 3];

                if ((v[a].z <= z) == (v[b].z <= z))
                {
                    continue;
                }

                crosses = true;

                if (v[a].z > z)
                {
                    from = hit(b, a);
                }
                else
                {
                    to = hit(a, b);
                }
            }

            // Includes fully coplanar faces.
            if (!crosses)
            {
                continue;
            }

            // =================================================
            // GEOMETRIC VALIDATION
            // =================================================

            double area;

            try
            {
                area = geometry::faceArea(mesh, f);
            }
            catch (const std::overflow_error&)
            {
                result.diagnostics.push_back({
                    SectionIssue::PrecisionLoss,
                    f
                });

                continue;
            }

            if (area == 0.0)
            {
                result.diagnostics.push_back({
                    SectionIssue::DegenerateFace,
                    f
                });

                continue;
            }

            if (
                !from ||
                !to ||
                !std::isfinite(area)
            )
            {
                result.diagnostics.push_back({
                    SectionIssue::PrecisionLoss,
                    f
                });

                continue;
            }

            // Both intersections resolve to the same
            // original vertex at a point tangency.
            if (from->key == to->key)
            {
                continue;
            }

            // Distinct topological intersections can
            // collapse onto one representable XY point.
            if (
                from->x == to->x &&
                from->y == to->y
            )
            {
                result.diagnostics.push_back({
                    SectionIssue::PrecisionLoss,
                    f
                });

                continue;
            }

            // =================================================
            // DUPLICATE AND TANGENCY HANDLING
            // =================================================

            // Canonicalize only the lookup key.
            // Keep the directed segment.
            std::array<SectionKey, 2> key{
                from->key,
                to->key
            };

            if (key[1] < key[0])
            {
                std::swap(key[0], key[1]);
            }

            auto [it, fresh] = pending.try_emplace(
                key,
                Candidate{
                    {*from, *to, f}
                }
            );

            if (fresh)
            {
                continue;
            }

            auto& old = it->second;

            const auto other =
                old.segment.face;

            const auto& previous =
                mesh.faces()[other].indices;

            // Two distinct faces rising from the same
            // horizontal edge contribute opposite
            // directions at a tangential ridge.
            const bool ridge =
                !old.removed &&
                from->isVertex() &&
                to->isVertex() &&
                old.segment.from.key == to->key &&
                !std::is_permutation(
                    ids.begin(),
                    ids.end(),
                    previous.begin(),
                    previous.end()
                );

            old.removed = true;

            if (!ridge)
            {
                result.diagnostics.push_back({
                    SectionIssue::DuplicateSegment,
                    f,
                    other
                });
            }
        }

        // =====================================================
        // FINAL SECTION
        // =====================================================

        for (const auto& entry : pending)
        {
            if (!entry.second.removed)
            {
                result.segments.push_back(
                    entry.second.segment
                );
            }
        }

        return result;
    }
}