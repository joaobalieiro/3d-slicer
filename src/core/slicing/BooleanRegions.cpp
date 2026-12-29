#include "BooleanRegions.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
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

        // One classified solid has disjoint, directed cycles. Each vertex
        // has exactly one incoming and one outgoing source. No cuts, radial
        // sorting or new winding tests are required for a single plane.
        bool singleSolid(BooleanOverlay& out, const ContourSet& set,
                         std::span<const Segment2> lines)
        {
            const Id n = lines.size();
            struct Link { Id prev, next, forward; };
            std::vector<Link> links(n, {n, n, n});
            Id count = 0;
            for (const auto& loop : set.loops)
            {
                if (loop.size() < 3)
                    return false;
                Id i = loop.back();
                for (Id j : loop)
                {
                    if (i >= n || j >= n || links[i].next != n ||
                        lines[i].from == lines[i].to)
                        return false;
                    const auto a = lines[i].to, b = lines[j].from;
                    // The general path may choose either sign of a shared zero.
                    if (a != b || std::signbit(a.x) != std::signbit(b.x) ||
                        std::signbit(a.y) != std::signbit(b.y))
                        return false;
                    links[i].next = j;
                    links[j].prev = i;
                    i = j;
                    ++count;
                }
            }
            if (count != n)
                return false;

            // Match splitEdges' first encounter order, including shuffled input.
            auto& g = out.graph;
            std::vector<Id> source;
            source.reserve(n);
            g.vertices.reserve(n);
            g.starts.assign(n, n);
            const auto vertex = [&](Id i, Point2 p)
            {
                if (g.starts[i] == n)
                {
                    g.starts[i] = g.vertices.size();
                    g.vertices.push_back(p);
                    source.push_back(i);
                }
            };
            for (Id i = 0; i < n; ++i)
            {
                vertex(i, lines[i].from);
                vertex(links[i].next, lines[i].to);
            }

            // Emit the canonical (smaller, larger) edge pairs in lexical
            // order. Each vertex has at most two higher neighbours.
            g.edges.reserve(n);
            g.uses.reserve(n);
            out.original.assign(n, true);
            out.left.assign(2 * n, 0);
            const unsigned char material = out.firstB ? 1 : 2;
            for (Id v = 0; v < n; ++v)
            {
                const Id i = source[v];
                const Id prev = links[i].prev;
                const Id a = g.starts[prev], b = g.starts[links[i].next];
                const auto emit = [&](Id w, Id k, bool reversed)
                {
                    if (w <= v)
                        return;
                    const Id h = 2 * g.edges.size() + Id(reversed);
                    links[k].forward = h;
                    g.edges.push_back({v, w, g.uses.size(), 1});
                    g.uses.push_back({k, reversed});
                    out.left[h] = material;
                };
                if (a < b)
                    emit(a, prev, true);
                emit(b, i, false);
                if (a >= b)
                    emit(a, prev, true);
            }

            g.next.resize(2 * n);
            for (const auto& link : links)
            {
                const Id h = link.forward, k = links[link.next].forward;
                g.next[h] = k;
                g.next[k ^ 1] = h ^ 1;
            }
            return true;
        }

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
            queue.reserve(n);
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
                    // The entire segment is strictly left of the query
                    // or a robust orientation test decides the crossing.
                    if ((s.from.x >= p.x || s.to.x >= p.x) && orient2D(s, p) != delta)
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
        bool project,
        bool trackMaterial = true
    )
    {
        BooleanOverlay out;
        std::vector<Segment2> lines;
        const ContourSet* single = nullptr;
        const auto append = [&](const RegionSet& r)
        {
            const auto& s = r.contours.section;
            if (!r.area || !std::isfinite(*r.area) || *r.area < 0 ||
                r.diagnostic || !r.contours.clean() ||
                r.boundaries.size() != r.contours.loops.size() ||
                !std::isfinite(s.z) || (out.z && *out.z != s.z))
                throw std::invalid_argument("Invalid region or plane mismatch.");

            out.z = s.z;
            if (!s.segments.empty())
            {
                single = lines.empty() ? &r.contours : nullptr;
                if (lines.empty())
                    lines.reserve(s.segments.size());
            }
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

        // Every input, even an empty one, must pass the plane checks above.
        if (single && singleSolid(out, *single, lines))
        {
            if (!project || !trackMaterial)
                return out;
            // A tracked projection also needs the original component links.
        }
        else
            out.graph = buildArrangement(lines);

        std::array<std::vector<Domain>, 2> domains;
        if (project && trackMaterial)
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
        PlaneRegions b,
        bool trackMaterial
    )
    {
        return assembleOverlay(a, b, true, trackMaterial);
    }

    static BooleanResult boundaries(
        const BooleanOverlay& overlay, unsigned states, std::vector<Sum>* terms
    )
    {
        const auto& g = overlay.graph;
        const Id n = g.next.size();
        const auto inside = [&](Id h)
        {
            return (states & (1u << overlay.left[h])) != 0;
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
            if (terms)
                terms->push_back(local);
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

    BooleanResult selectBoolean(const BooleanOverlay& overlay, BooleanOp op)
    {
        return boundaries(overlay, static_cast<unsigned>(op), nullptr);
    }

    // Place disconnected walks in the innermost surrounding pocket.
    static bool attachIslands(
        const BooleanOverlay& o,
        std::span<const BooleanLoop> loops,
        std::span<const Id> outer,
        std::span<const Id> roots,
        std::span<Id> owner
    )
    {
        const auto& g = o.graph;
        const Id none = loops.size();
        struct Query { Point2 p; Id root, seen; bool odd = false; };
        std::vector<Query> queries;
        for (Id root : roots)
        {
            if (owner[root] != none)
                continue;
            // At the leftmost original vertex the negative X ray
            // cannot cross this walk's own connected component.
            std::optional<Point2> p;
            Id h = root;
            do
            {
                const Id v = g.origin(h);
                if (o.original[v] && (!p || g.vertices[v].x < p->x))
                    p = g.vertices[v];
                h = g.next[h];
            }
            while (h != root);
            if (!p)
                return false;
            queries.push_back({*p, root, none});
        }
        std::sort(queries.begin(), queries.end(), [](auto a, auto b)
        {
            return a.p.y < b.p.y;
        });

        // Internal split vertices occur twice on each input segment.
        // XOR cancels their IDs, recovering the exact original endpoint.
        auto ends = g.starts;
        for (const auto& edge : g.edges)
            for (Id k = 0; k < edge.useCount; ++k)
                ends[g.uses[edge.firstUse + k].source] ^= edge.from ^ edge.to;

        const auto line = [&](Id h)
        {
            const Id i = g.uses[g.edges[h / 2].firstUse].source;
            return Segment2{g.vertices[g.starts[i]], g.vertices[ends[i]]};
        };
        const auto above = [&](Id h, double y)
        {
            const Id v = g.origin(h);
            const double value = g.vertices[v].y;
            if (value != y || o.original[v])
                return value > y;
            return crossingAbove(line(h), line(g.next[h ^ 1]), y);
        };

        std::vector<Query*> touched;
        std::vector<double> left;
        for (Id i = 0; i < outer.size(); ++i)
        {
            const auto& path = loops[outer[i]].path;
            left.push_back(g.vertices[g.origin(path.front())].x);
            touched.clear();
            for (Id h : path)
            {
                const auto a = g.vertices[g.origin(h)];
                const auto b = g.vertices[g.origin(h ^ 1)];
                left[i] = (std::min)(left[i], a.x);
                const auto [lo, hi] = std::minmax(a.y, b.y);
                const auto s = line(h);
                if (s.from.y == s.to.y)
                    continue;

                auto it = std::lower_bound(queries.begin(), queries.end(), lo,
                    [](const Query& q, double y) { return q.p.y < y; });

                for (; it != queries.end() && it->p.y <= hi; ++it)
                {
                    const auto p = it->p;
                    if ((s.from.x >= p.x && s.to.x >= p.x) ||
                        above(h, p.y) == above(h ^ 1, p.y) ||
                        orient2D(s, p) != (s.to.y > s.from.y ? -1 : 1))
                        continue;

                    if (it->seen != i)
                    {
                        it->seen = i;
                        touched.push_back(&*it);
                    }
                    it->odd = !it->odd;
                }
            }

            // Among nested containers choose the innermost.
            for (auto* q : touched)
            {
                if (!q->odd)
                    continue;
                q->odd = false;
                auto& id = owner[q->root];
                if (id != none && left[id] == left[i])
                    return false;
                if (id == none || left[i] > left[id])
                    id = i;
            }
        }

        return true;
    }

    std::optional<VoidSection> classifyVoids(const BooleanOverlay& o)
    {
        if (!o.z && !o.left.empty())
            throw std::invalid_argument("Expected a single plane.");

        // Select state 00. Only bounded regions have a finite area.
        std::vector<Sum> terms;
        auto loops = boundaries(o, 1u, &terms).loops;
        VoidSection out;
        bool bounded = false;
        for (const auto& loop : loops)
        {
            if (!loop.signedArea)
                return {};
            bounded |= *loop.signedArea > 0;
        }
        if (!bounded)
        {
            out.exterior = std::move(loops);
            return out;
        }

        const auto& g = o.graph;
        const Id n = g.next.size(), none = loops.size();
        std::vector<Id> outer;
        std::vector<Id> walk(n, n), owner(n, none);
        std::vector<Id> roots;

        // Every edge has material on at least one side. On the free
        // side next follows the same face, including tangent islands.
        for (Id i = 0; i < loops.size(); ++i)
        {
            const auto& loop = loops[i];
            const Id start = loop.path.front();
            if (walk[start] == n)
            {
                roots.push_back(start);
                Id h = start;
                do
                {
                    walk[h] = start;
                    h = g.next[h];
                }
                while (h != start);
            }

            if (*loop.signedArea > 0)
            {
                auto& id = owner[walk[start]];
                if (id != none)
                    return {};
                id = outer.size();
                outer.push_back(i);
            }
        }

        if (!attachIslands(o, loops, outer, roots, owner))
            return {};

        out.pockets.resize(outer.size());
        for (Id i = 0; i < loops.size(); ++i)
        {
            auto& loop = loops[i];
            const Id id = owner[walk[loop.path.front()]];
            if (id == none)
            {
                out.exterior.push_back(std::move(loop));
                continue;
            }

            if (i == outer[id])
                continue;

            // Retain the original error bounds when subtracting islands.
            auto& total = terms[outer[id]];
            const auto& t = terms[i];
            const double scale = total.scale + t.scale;
            total.add(t.value);
            total.add(t.correction);
            total.scale = scale;
            total.noise += t.noise;
            out.pockets[id].boundaries.push_back(std::move(loop));
        }

        for (Id i = 0; i < outer.size(); ++i)
        {
            const auto area = terms[outer[i]].area();
            if (!area || *area <= 0)
                return {};
            auto& p = out.pockets[i];
            p.area = *area;
            p.boundaries.insert(p.boundaries.begin(), std::move(loops[outer[i]]));

            // A turn between two input sources survives further subdivision.
            const auto source = [&](Id h)
            {
                return g.uses[g.edges[h / 2].firstUse].source;
            };
            for (Id h : p.boundaries.front().path)
            {
                p.corner = {source(h), source(g.next[h])};
                if (p.corner[0] != p.corner[1])
                    break;
            }
            if (p.corner[0] == p.corner[1])
                return {};
        }
        return out;
    }

    std::optional<std::vector<Id>> projectedVoids(
        const BooleanOverlay& map, const VoidSection& plane, bool lower
    )
    {
        const auto& g = map.graph;
        const Id n = map.left.size(), none = plane.pockets.size();
        if (!none)
            return std::vector<Id>(n, 0);

        const unsigned mask = lower ? 2u : 1u;
        const Id offset = lower ? map.firstB : 0;
        // A pair of consecutive directed sources identifies one turn.
        std::map<std::array<Id, 2>, Id> corners;
        for (Id i = 0; i < none; ++i)
            if (!corners.emplace(plane.pockets[i].corner, i).second)
                return {};

        const auto source = [&](Id h)
        {
            const auto& e = g.edges[h / 2];
            for (Id k = 0; k < e.useCount; ++k)
            {
                const Id s = g.uses[e.firstUse + k].source;
                if ((s >= map.firstB) == lower)
                    return s - offset;
            }
            throw std::logic_error("Missing projected source.");
        };

        // Cross seams introduced by the other plane, never a material wall.
        std::vector<Id> face(n, n), owner(n, none), roots, queue;
        std::vector<Id> outer;
        const auto next = [&](Id h)
        {
            Id b = g.next[h];
            while (!(map.left[b ^ 1] & mask))
                b = g.next[b ^ 1];
            return b;
        };
        std::vector<BooleanLoop> loops(none);
        for (Id start = 0; start < n; ++start)
        {
            if (face[start] != n || (map.left[start] & mask))
                continue;
            queue.clear();
            const auto visit = [&](Id h)
            {
                if (face[h] == n)
                {
                    face[h] = start;
                    queue.push_back(h);
                }
            };
            visit(start);
            Id root = start, id = none;
            for (Id j = 0; j < queue.size(); ++j)
            {
                const Id h = queue[j];
                const Id v = g.origin(h), r = g.origin(root);
                if (map.original[v] &&
                    (!map.original[r] || g.vertices[v].x < g.vertices[r].x))
                    root = h;
                visit(g.next[h]);
                if (!(map.left[h ^ 1] & mask))
                {
                    visit(h ^ 1);
                    continue;
                }

                const auto it = corners.find({source(h), source(next(h))});
                if (it != corners.end())
                {
                    if (id != none || !loops[it->second].path.empty())
                        return {};
                    id = it->second;
                    loops[id].path.push_back(h);
                }
            }

            for (Id h : queue)
                face[h] = root;
            owner[root] = id;
            roots.push_back(root);
        }

        for (Id i = 0; i < none; ++i)
        {
            auto& path = loops[i].path;
            if (path.empty())
                return {};
            for (Id h = next(path.front()); h != path.front(); h = next(h))
                path.push_back(h);
            outer.push_back(i);
        }

        // A detached contour of the other plane can lie wholly inside a pocket.
        if (!attachIslands(map, loops, outer, roots, owner))
            return {};
        for (Id h = 0; h < n; ++h)
            face[h] = map.left[h] == 0 ? owner.at(face[h]) : none;
        return face;
    }
}