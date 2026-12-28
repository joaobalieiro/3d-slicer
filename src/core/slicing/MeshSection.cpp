#include "MeshSection.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <stdexcept>
#include <utility>

namespace slicer::slicing
{
    // The direct cut and the sweep share all geometric decisions.
    template<class Next>
    static MeshSection intersectFaces(
        const SliceSolid& solid,
        double z,
        Next next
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

        for (auto f = next(); f < mesh.faceCount(); f = next())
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

    MeshSection sectionMesh(const SliceSolid& solid, double z)
    {
        std::size_t face = 0;
        return intersectFaces(solid, z, [&]() { return face++; });
    }

    namespace
    {
        // lower_bound over the actual midpoint sequence, including the
        // shortened last interval. The quotient is only a starting hint.
        std::size_t firstSample(const LayerPlan& plan, double z)
        {
            if (z <= 0) return 0;
            if (z > plan.top()) return plan.size();

            const auto guess = static_cast<std::size_t>(z / plan.height());
            auto i = (std::min)(guess, plan.size() - 1);
            if (plan.at(i).plane < z)
            {
                do { ++i; } while (i < plan.size() && plan.at(i).plane < z);
            }
            else
            {
                while (i && plan.at(i - 1).plane >= z) --i;
            }
            return i;
        }
    }

    SectionSweep::SectionSweep(SliceSolid solid, LayerPlan plan)
        : m_solid(std::move(solid)), m_plan(plan)
    {
        if (!m_solid.mesh || !m_solid.mesh->faceCount() ||
            plan.status() != PlanStatus::Ready)
            throw std::invalid_argument("Expected a usable solid and layer plan.");

        const auto& box = m_solid.bounds;
        if (!std::isfinite(box.minimum.z) || !std::isfinite(box.maximum.z) ||
            box.minimum.z > box.maximum.z)
            throw std::invalid_argument("Invalid vertical bounds.");

        m_first = firstSample(plan, box.minimum.z);
        m_stop = firstSample(plan, box.maximum.z);
        const auto& mesh = *m_solid.mesh;
        const auto count = mesh.faceCount();
        const auto span = m_stop - m_first;
        if (span <= 1 || count > end) return;

        m_links.resize(count);
        // Avoid a large table for a tall solid with very few faces.
        if (span / 16 <= count) m_heads.assign(span, end);
        const auto& vertices = mesh.vertices();

        // Reverse insertion yields ascending original face IDs per bucket.
        for (auto f = count; f != 0;)
        {
            --f;
            const auto& ids = mesh.faces()[f].indices;
            const double a = vertices[ids[0]].z;
            const double b = vertices[ids[1]].z;
            const double c = vertices[ids[2]].z;
            const double low = (std::min)({a, b, c});
            const double high = (std::max)({a, b, c});
            if (low == high) continue;

            const auto start = firstSample(m_plan, low);
            if (start < m_first || start >= m_stop || m_plan.at(start).plane >= high)
                continue;

            auto& head = m_heads.empty()
                ? m_sparse.try_emplace(start, end).first->second
                : m_heads[start - m_first];
            m_links[f] = std::exchange(head, static_cast<Link>(f));
        }
    }

    MeshSection SectionSweep::next()
    {
        const auto i = m_index;
        const auto z = m_plan.at(i).plane;
        ++m_index;
        m_visits = 0;
        if (i < m_first || i >= m_stop)
            return MeshSection{m_solid.origin, z};

        const auto& mesh = *m_solid.mesh;
        if (m_links.empty())
        {
            m_visits = mesh.faceCount();
            return sectionMesh(m_solid, z);
        }

        Link incoming = end;
        if (!m_heads.empty())
            incoming = m_heads[i - m_first];
        else if (!m_sparse.empty() && m_sparse.begin()->first == i)
        {
            incoming = m_sparse.begin()->second;
            m_sparse.erase(m_sparse.begin());
        }

        // Merge survivors and arrivals by face number. Reuse each consumed
        // link only after reading it. This also preserves diagnostic order.
        Link active = std::exchange(m_active, end);
        Link* tail = &m_active;
        const double nextZ = m_index < m_stop
            ? m_plan.at(m_index).plane : m_solid.bounds.maximum.z;
        const auto& vertices = mesh.vertices();
        auto result = intersectFaces(m_solid, z, [&]() -> std::size_t
        {
            auto& head = active < incoming ? active : incoming;
            if (head == end) return mesh.faceCount();
            const auto f = head;
            head = m_links[f];
            ++m_visits;
            const auto& ids = mesh.faces()[f].indices;
            if (vertices[ids[0]].z > nextZ || vertices[ids[1]].z > nextZ ||
                vertices[ids[2]].z > nextZ)
            {
                *tail = f;
                tail = &m_links[f];
            }
            return f;
        });
        *tail = end;
        return result;
    }
}