#include "MeshSection.hpp"

#include <algorithm>
#include <cmath>
#include <bit>
#include <stdexcept>
#include <utility>

namespace slicer::slicing
{
    void detail::orderKeys(std::vector<KeyRef>& refs, std::span<const SectionSegment> segments)
    {
        const auto other = [&](const KeyRef& r) -> const SectionKey&
        {
            const auto& e = segments[r.slot / 2];
            return r.slot % 2 ? e.from.key : e.to.key;
        };
        const auto less = [&](const KeyRef& a, const KeyRef& b)
        {
            if (a.key[0] != b.key[0]) return a.key[0] < b.key[0];
            if (a.key[1] != b.key[1]) return a.key[1] < b.key[1];
            if (!segments.empty() && other(a) != other(b)) return other(a) < other(b);
            return a.slot < b.slot;
        };

        if (std::is_sorted(refs.begin(), refs.end(), less)) return;
        constexpr unsigned bits = 10;
        constexpr std::size_t bins = 1u << bits;
        if (refs.size() < bins)
        {
            std::sort(refs.begin(), refs.end(), less);
            return;
        }

        // Partition on the most significant varying bits of the first
        // integer key. No shift, rounding or tolerance is applied to XY.
        auto lo = refs.front().key[0], hi = lo;
        for (const auto& r : refs)
        {
            lo = (std::min)(lo, r.key[0]);
            hi = (std::max)(hi, r.key[0]);
        }
        if (lo == hi)
        {
            std::sort(refs.begin(), refs.end(), less);
            return;
        }
        const auto width = static_cast<unsigned>(std::bit_width(hi - lo));
        const auto shift = width > bits ? width - bits : 0;
        const auto bin = [&](const KeyRef& r) { return (r.key[0] - lo) >> shift; };
        std::array<std::size_t, bins> offsets{};
        for (const auto& r : refs) ++offsets[bin(r)];
        std::size_t sum = 0;
        for (auto& offset : offsets) sum += std::exchange(offset, sum);

        std::vector<KeyRef> sorted(refs.size());
        for (const auto& r : refs) sorted[offsets[bin(r)]++] = r;
        std::size_t first = 0;
        for (const auto last : offsets)
        {
            if (last - first > 1)
                std::sort(sorted.data() + first, sorted.data() + last, less);
            first = last;
        }
        refs.swap(sorted);
    }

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

        std::vector<SectionSegment> pending;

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

            pending.push_back({*from, *to, f});
        }

        // Keep the undirected order separate from directed geometry. The low
        // bit selects the smaller endpoint. No points are copied during sort.
        using Ref = detail::KeyRef;
        std::vector<Ref> order;
        order.reserve(pending.size());
        for (std::size_t i = 0; i < pending.size(); ++i)
        {
            const auto& e = pending[i];
            const bool flip = e.to.key < e.from.key;
            order.push_back({flip ? e.to.key : e.from.key, 2 * i + flip});
        }
        const auto high = [&](const Ref& r) -> const SectionKey&
        {
            const auto& e = pending[r.slot / 2];
            return r.slot % 2 ? e.from.key : e.to.key;
        };

        detail::orderKeys(order, pending);

        // For a repeated key, only the second incidence may cancel a ridge.
        // Any additional incidence still refers to the original face.
        result.segments.reserve(order.size());
        const auto initial = result.diagnostics.size();
        for (std::size_t i = 0; i < order.size();)
        {
            const auto& first = pending[order[i].slot / 2];
            auto j = i + 1;
            while (j < order.size() && order[j].key == order[i].key &&
                   high(order[i]) == high(order[j]))
            {
                const auto& edge = pending[order[j].slot / 2];
                const auto& a = mesh.faces()[first.face].indices;
                const auto& b = mesh.faces()[edge.face].indices;
                const bool ridge = j == i + 1 && edge.from.isVertex() && edge.to.isVertex() &&
                    first.from.key == edge.to.key &&
                    !std::is_permutation(b.begin(), b.end(), a.begin(), a.end());
                if (!ridge)
                    result.diagnostics.push_back({
                        SectionIssue::DuplicateSegment, edge.face, first.face
                    });
                ++j;
            }
            if (j == i + 1) result.segments.push_back(first);
            i = j;
        }

        // Each face can produce at most one diagnostic. Restore traversal
        // order when deferred duplicate checks added any.
        if (result.diagnostics.size() != initial)
            std::sort(result.diagnostics.begin(), result.diagnostics.end(),
                [](const auto& a, const auto& b) { return a.face < b.face; });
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

    SectionSweep::SectionSweep(SliceSolid solid, LayerPlan plan, StackControl work)
        : m_solid(std::move(solid)), m_plan(plan)
    {
        if (!m_solid.mesh || !m_solid.mesh->faceCount() ||
            plan.status() != PlanStatus::Ready)
            throw std::invalid_argument("Expected a usable solid and layer plan.");

        const auto& box = m_solid.bounds;
        if (!std::isfinite(box.minimum.z) || !std::isfinite(box.maximum.z) ||
            box.minimum.z > box.maximum.z)
            throw std::invalid_argument("Invalid vertical bounds.");

        work.checkpoint();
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
            if ((f & 16383u)==0) work.checkpoint();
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