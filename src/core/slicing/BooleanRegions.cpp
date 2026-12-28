#include "BooleanRegions.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <tuple>
#include <utility>

namespace slicer::slicing
{
    namespace
    {
        using Id = std::size_t;
        using Depth = std::array<std::ptrdiff_t, 2>;

        struct Domain
        {
            Id solid = 0;
            Id code = 0;
        };

        struct Component
        {
            Id begin, end, outer;
            Point2 point;
            Depth outside{};
            std::array<Domain, 2> enclosing{};
        };

        // Each exterior or island owns its immediate holes.
        // The first segment plus one reserves zero for empty space.
        std::vector<Domain> domainsOf(PlaneRegions a)
        {
            std::vector<Domain> domains;

            for (const auto block : {a.parts, a.supports})
            {
                for (const auto& r : block)
                {
                    const Id base = domains.size();

                    const auto& loops = r.contours.loops;

                    domains.resize(
                        base + r.contours.section.segments.size()
                    );

                    for (Id i = 0; i < loops.size(); ++i)
                    {
                        const auto& b = r.boundaries[i];

                        const Id owner =
                            b.role() == BoundaryRole::Hole
                                ? b.parent.value()
                                : i;

                        const Id code =
                            base + loops.at(owner).at(0) + 1;

                        for (Id s : loops[i])
                        {
                            domains.at(base + s) = {
                                base,
                                code
                            };
                        }
                    }
                }
            }

            return domains;
        }

        void label(
            BooleanOverlay& out,
            std::span<const Segment2> lines,
            const std::array<std::vector<Domain>, 2>& domains
        )
        {
            const auto& g = out.graph;
            const Id n = g.next.size();
            std::vector<Depth> depth(n);
            out.original.resize(g.vertices.size());
            for (Id v : g.starts)
                out.original[v] = true;

            const auto ray = [&](Id h)
            {
                const auto& u = g.uses[g.edges[h / 2].firstUse];
                auto s = lines[u.source];
                if (u.reversed != bool(h & 1))
                    std::swap(s.from, s.to);
                return s;
            };

            std::vector<Component> parts;
            std::vector<Id> queue;
            out.left.assign(n, 4);

            const auto visit = [&](Id h, Depth d)
            {
                if (out.left[h] == 4)
                {
                    out.left[h] = 0;
                    depth[h] = d;
                    queue.push_back(h);
                }
                else if (depth[h] != d)
                    throw std::logic_error("Inconsistent boundary winding.");
            };

            for (Id start = 0; start < n; ++start)
            {
                if (out.left[start] != 4)
                    continue;

                const Id begin = queue.size();
                Id outer = n;
                Point2 p{};
                visit(start, {});

                for (Id k = begin; k < queue.size(); ++k)
                {
                    const Id h = queue[k];
                    const Id v = g.origin(h);
                    const auto q = g.vertices[v];

                    // At the leftmost original vertex, the most CCW
                    // outgoing ray has the local exterior on its left.
                    if (out.original[v] &&
                        (outer == n || std::tie(q.x, q.y) < std::tie(p.x, p.y) ||
                         (q == p && orient2D(ray(outer), ray(h).to) > 0)))
                    {
                        outer = h;
                        p = q;
                    }

                    auto d = depth[h];
                    visit(g.next[h], d);
                    const auto& e = g.edges[h / 2];
                    for (Id i = 0; i < e.useCount; ++i)
                    {
                        const auto& u = g.uses[e.firstUse + i];
                        d[u.source >= out.firstB] +=
                            (u.reversed == bool(h & 1)) ? -1 : 1;
                    }
                    visit(h ^ 1, d);
                }

                if (outer == n)
                    throw std::logic_error("Missing component anchor.");
                parts.push_back({begin, queue.size(), outer, p});
            }

            // A local exterior can lie inside another disconnected loop.
            // Query the negative X ray with a half-open Y interval.
            std::sort(parts.begin(), parts.end(), [](const auto& a, const auto& b)
            {
                return a.point.y < b.point.y;
            });

            for (Id i = 0; i < lines.size(); ++i)
            {
                const auto& s = lines[i];
                const auto [lo, hi] = std::minmax(s.from.y, s.to.y);
                if (lo == hi)
                    continue;

                auto it = std::lower_bound(parts.begin(), parts.end(), lo,
                    [](const Component& c, double y) { return c.point.y < y; });

                const int delta = s.to.y > s.from.y ? -1 : 1;
                for (; it != parts.end() && it->point.y < hi; ++it)
                {
                    const auto p = it->point;
                    if (s.from.x >= p.x && s.to.x >= p.x)
                        continue;
                    if (orient2D(s, p) != delta)
                        continue;

                    const Id group = i >= out.firstB;
                    it->outside[group] += delta;

                    if (!domains[group].empty())
                    {
                        // Cancel holes only within the same solid.
                        // Each plane uses its own source numbering.
                        auto& hit = it->enclosing[group];
                        const auto d = domains[group][i - (group ? out.firstB : 0)];

                        if (!hit.code || hit.solid == d.solid)
                        {
                            hit.solid = d.solid;

                            hit.code ^= d.code;
                        }
                    }
                }
            }

            std::array<std::vector<FaceLink>, 2> links;

            for (const auto& c : parts)
            {
                for (Id group = 0; group < 2; ++group)
                {
                    if (domains[group].empty() || c.outside[group] <= 0)
                        continue;

                    const Id code = c.enclosing[group].code;
                    if (!code)
                        throw std::logic_error("Missing enclosing region.");

                    links[group].push_back({c.outer, code - 1});
                }

                for (Id k = c.begin; k < c.end; ++k)
                {
                    const Id h = queue[k];
                    for (Id group = 0; group < 2; ++group)
                    {
                        const auto value = depth[h][group] -
                            depth[c.outer][group] + c.outside[group];
                        if (value < 0)
                            throw std::logic_error("Negative material winding.");
                        if (value > 0)
                            out.left[h] |= static_cast<unsigned char>(1u << group);
                    }
                }
            }

            if (!domains[0].empty())
                out.material = materialSources(g, out.left, out.firstB, links[0]);

            if (!domains[1].empty())
                out.lowerMaterial = materialSources(
                    g, out.left, out.firstB, links[1], true
                );
        }

        // Compensated summation with a relative cancellation filter.
        struct Sum
        {
            double value = 0, correction = 0, scale = 0, noise = 0;

            void add(double x)
            {
                const double next = value + x;
                correction += std::abs(value) >= std::abs(x)
                    ? (value - next) + x : (x - next) + value;
                value = next;
                scale += std::abs(x);
            }

            std::optional<double> area() const
            {
                const double a = (value + correction) * 0.5;
                constexpr double eps = std::numeric_limits<double>::epsilon();
                if (!std::isnormal(a) || !(std::abs(a) > 16 * eps * scale) ||
                    !(noise * 0.5 <= std::sqrt(eps) * std::abs(a)))
                    return {};
                return a;
            }
        };
    }

    static BooleanOverlay assembleOverlay(
        PlaneRegions a,
        PlaneRegions b,
        bool project
    )
    {
        BooleanOverlay out;
        std::vector<Segment2> lines;
        const auto append = [&](const RegionSet& r)
        {
            const auto& s = r.contours.section;
            if (!r.area || !std::isfinite(*r.area) || *r.area < 0 ||
                r.diagnostic || !r.contours.clean() ||
                r.boundaries.size() != r.contours.loops.size() ||
                !std::isfinite(s.z) || (out.z && *out.z != s.z))
                throw std::invalid_argument("Invalid region or plane mismatch.");

            out.z = s.z;
            for (const auto& e : s.segments)
                lines.push_back({{e.from.x, e.from.y}, {e.to.x, e.to.y}});
        };

        for (const auto& r : a.parts)
            append(r);

        for (const auto& r : a.supports)
            append(r);

        out.firstB = lines.size();

        // Only a projection permits distinct
        // heights between groups.
        if (project)
            out.z.reset();

        for (const auto& r : b.parts)
            append(r);

        for (const auto& r : b.supports)
            append(r);

        if (project)
            out.z.reset();

        out.graph = buildArrangement(lines);

        std::array<std::vector<Domain>, 2> domains;
        if (project)
        {
            domains[0] = domainsOf(a);
            domains[1] = domainsOf(b);
        }

        label(out, lines, domains);

        return out;
    }

    BooleanOverlay buildBooleanOverlay(
        std::span<const RegionSet> a,
        std::span<const RegionSet> b
    )
    {
        return assembleOverlay({a}, {b}, false);
    }

    BooleanOverlay projectRegionsXY(
        PlaneRegions a,
        PlaneRegions b
    )
    {
        return assembleOverlay(a, b, true);
    }

    BooleanResult selectBoolean(const BooleanOverlay& overlay, BooleanOp op)
    {
        const auto& g = overlay.graph;
        const Id n = g.next.size();
        const auto inside = [&](Id h)
        {
            return (static_cast<unsigned>(op) & (1u << overlay.left[h])) != 0;
        };

        BooleanResult result;
        std::vector<bool> seen(n);
        std::vector<Id> at(g.vertices.size(), n), path;
        Sum total;
        bool valid = true;

        // Bound XY rounding only for constructed intersections.
        const auto error = [&](Id v)
        {
            if (overlay.original[v])
                return Point2{};
            using L = std::numeric_limits<double>;
            const auto p = g.vertices[v];
            return Point2{L::epsilon() * std::abs(p.x) + L::denorm_min(),
                          L::epsilon() * std::abs(p.y) + L::denorm_min()};
        };

        // Split a walk at repeated vertex IDs, even at tangent holes.
        const auto close = [&](Id begin)
        {
            BooleanLoop loop;
            loop.path.assign(path.begin() + begin, path.end());
            path.resize(begin);

            const auto p = g.vertices[g.origin(loop.path.front())];
            Sum local;
            bool collapsed = false;
            for (Id h : loop.path)
            {
                const Id i = g.origin(h), j = g.origin(h ^ 1);
                const auto a = g.vertices[i], b = g.vertices[j];
                at[i] = n;
                collapsed |= a == b;

                // Perturbation of twice the area over a closed path.
                const auto da = error(i), db = error(j);
                const double noise = (da.x + db.x) * std::abs(b.y - a.y) +
                                     (da.y + db.y) * std::abs(b.x - a.x) +
                                     da.x * db.y + da.y * db.x;
                local.noise += noise;
                total.noise += noise;

                const double u = (a.x - p.x) * (b.y - p.y);
                const double v = (a.y - p.y) * (b.x - p.x);
                local.add(u);
                local.add(-v);
                total.add(u);
                total.add(-v);
            }
            if (!collapsed)
                loop.signedArea = local.area();
            valid &= loop.signedArea.has_value();
            result.loops.push_back(std::move(loop));
        };

        for (Id start = 0; start < n; ++start)
        {
            if (seen[start] || !inside(start) || inside(start ^ 1))
                continue;

            Id h = start;
            do
            {
                seen[h] = true;
                at[g.origin(h)] = path.size();
                path.push_back(h);
                const Id end = g.origin(h ^ 1);
                if (at[end] != n)
                    close(at[end]);

                // Bypass internal seams, keeping material on the left.
                h = g.next[h];
                while (inside(h ^ 1))
                    h = g.next[h ^ 1];
            }
            while (h != start);
        }

        if (result.loops.empty())
            result.area = 0;
        else if (valid)
        {
            const auto a = total.area();
            if (a && *a > 0)
                result.area = a;
        }
        return result;
    }
}