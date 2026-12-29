#include "PlanarArrangement.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <tuple>

namespace slicer::slicing
{
    namespace
    {
        using Id = std::size_t;
        using Input = std::span<const Segment2>;

        struct Box
        {
            double lo, hi, bottom, top;
            Id id;
        };

        // Count closed interval overlaps without enumerating pairs.
        double sortAndCount(std::vector<Box>& boxes)
        {
            std::sort(boxes.begin(), boxes.end(), [](const Box& a, const Box& b)
            {
                return std::tie(a.lo, a.id) < std::tie(b.lo, b.id);
            });

            double count = 0;
            for (auto i = boxes.begin(); i != boxes.end(); ++i)
            {
                const auto end = std::upper_bound(i + 1, boxes.end(), i->hi,
                    [](double x, const Box& b) { return x < b.lo; });
                count += static_cast<double>(end - (i + 1));
            }
            return count;
        }

        std::vector<SegmentPair> candidates(Input s)
        {
            std::vector<Box> x, y;
            x.reserve(s.size());
            y.reserve(s.size());

            for (Id i = 0; i < s.size(); ++i)
            {
                const auto [a, b] = s[i];
                if (a == b || !std::isfinite(a.x) || !std::isfinite(a.y) ||
                    !std::isfinite(b.x) || !std::isfinite(b.y))
                    throw std::invalid_argument("Invalid planar segment.");

                const auto [l, r] = std::minmax(a.x, b.x);
                const auto [d, u] = std::minmax(a.y, b.y);
                x.push_back({l, r, d, u, i});
                y.push_back({d, u, l, r, i});
            }

            const auto& boxes = sortAndCount(x) <= sortAndCount(y) ? x : y;
            std::vector<SegmentPair> pairs;

            for (Id i = 0; i < boxes.size(); ++i)
            {
                const auto& a = boxes[i];
                for (Id j = i + 1; j < boxes.size(); ++j)
                {
                    const auto& b = boxes[j];
                    if (b.lo > a.hi)
                        break;
                    if (b.bottom <= a.top && a.bottom <= b.top)
                        pairs.push_back({a.id, b.id});
                }
            }
            return pairs;
        }

        // Disjoint sets over input endpoints and pair contacts.
        struct Nodes
        {
            std::vector<Id> parent, size;

            explicit Nodes(Id n) : parent(n), size(n, 1)
            {
                std::iota(parent.begin(), parent.end(), Id{0});
            }

            Id find(Id i)
            {
                while (parent[i] != i)
                {
                    parent[i] = parent[parent[i]];
                    i = parent[i];
                }
                return i;
            }

            void join(Id i, Id j)
            {
                i = find(i);
                j = find(j);
                if (i == j)
                    return;
                if (size[i] < size[j])
                    std::swap(i, j);
                parent[j] = i;
                size[i] += size[j];
            }
        };

        struct Fragment
        {
            Id a, b, source;
            bool reversed;
        };

        void splitEdges(Input s, PlanarArrangement& out)
        {
            // The sweep emits each unordered pair once, so contact IDs
            // are dense. Endpoints of segment i use 2*i and 2*i+1.
            const auto cuts = buildSegmentCuts(s, candidates(s));
            const Id base = 2 * s.size();
            Nodes nodes(base + cuts.size() / 2);

            for (Id k = 0; k < cuts.size(); ++k)
            {
                const auto& c = cuts[k];
                const Id v = base + c.contact;
                if (k && cuts[k-1].edge == c.edge && cuts[k-1].rank == c.rank)
                    nodes.join(v, base + cuts[k-1].contact);

                // A proper crossing may round to an endpoint.
                if (c.relation == SegmentRelation::Crossing)
                    continue;
                if (c.point == s[c.edge].from)
                    nodes.join(v, 2 * c.edge);
                if (c.point == s[c.edge].to)
                    nodes.join(v, 2 * c.edge + 1);
            }

            std::vector<Id> ids(nodes.parent.size(), nodes.parent.size());
            const auto vertex = [&](Id key, Point2 p)
            {
                auto& id = ids[nodes.find(key)];
                if (id == ids.size())
                {
                    id = out.vertices.size();
                    out.vertices.push_back(p);
                }
                return id;
            };

            std::vector<Fragment> fragments;
            fragments.reserve(s.size());
            out.starts.reserve(s.size());
            Id k = 0;
            for (Id i = 0; i < s.size(); ++i)
            {
                Id prev = vertex(2 * i, s[i].from);
                out.starts.push_back(prev);
                const auto advance = [&](Id v)
                {
                    if (prev == v)
                        return;
                    const auto [a, b] = std::minmax(prev, v);
                    fragments.push_back({a, b, i, prev > v});
                    prev = v;
                };

                while (k < cuts.size() && cuts[k].edge == i)
                {
                    const auto& c = cuts[k++];
                    advance(vertex(base + c.contact, c.point));
                }
                advance(vertex(2 * i + 1, s[i].to));
            }

            std::sort(fragments.begin(), fragments.end(),
                [](const Fragment& a, const Fragment& b)
                {
                    return std::tie(a.a, a.b, a.source) <
                           std::tie(b.a, b.b, b.source);
                });

            out.uses.reserve(fragments.size());
            out.edges.reserve(s.size());
            for (const auto& f : fragments)
            {
                if (out.edges.empty() || out.edges.back().from != f.a ||
                    out.edges.back().to != f.b)
                {
                    if (out.vertices[f.a] == out.vertices[f.b])
                        out.collapsed.push_back(out.edges.size());
                    out.edges.push_back({f.a, f.b, out.uses.size(), 0});
                }
                out.uses.push_back({f.source, f.reversed});
                ++out.edges.back().useCount;
            }
        }

        void linkFaces(Input s, PlanarArrangement& out)
        {
            // Use original directions even when rounded endpoints coincide.
            const auto ray = [&](Id h)
            {
                const auto& use = out.uses[out.edges[h / 2].firstUse];
                auto line = s[use.source];
                if (use.reversed != bool(h & 1))
                    std::swap(line.from, line.to);
                return line;
            };

            const auto upper = [](Segment2 a)
            {
                return a.to.y > a.from.y ||
                       (a.to.y == a.from.y && a.to.x > a.from.x);
            };

            // Bucket outgoing rays by vertex. A cycle on one or two rays
            // has a unique predecessor relation, irrespective of angle.
            std::vector<Id> rays(2 * out.edges.size());
            std::vector<Id> offsets(out.vertices.size() + 1);
            for (const auto& edge : out.edges)
            {
                ++offsets[edge.from + 1];
                ++offsets[edge.to + 1];
            }
            std::partial_sum(offsets.begin(), offsets.end(), offsets.begin());
            for (Id h = 0; h < rays.size(); ++h)
                rays[offsets[out.origin(h)]++] = h;

            const auto before = [&](Id i, Id j)
            {
                const auto a = ray(i);
                const auto b = ray(j);
                if (upper(a) != upper(b))
                    return upper(a);

                // Both source lines contain the exact vertex.
                const int turn = orient2D(a, b.to);
                return turn ? turn > 0 : i < j;
            };

            out.next.resize(rays.size());
            Id begin = 0;
            for (Id v = 0; v < out.vertices.size(); ++v)
            {
                const Id end = offsets[v];
                if (end - begin > 2)
                    std::sort(rays.begin() + begin, rays.begin() + end, before);

                // Clockwise predecessor of the twin keeps the face on the left.
                for (Id i = begin; i < end; ++i)
                    out.next[rays[i] ^ 1] = rays[i == begin ? end - 1 : i - 1];
                begin = end;
            }
        }
    }

    std::vector<Id> materialSources(
        const PlanarArrangement& g,
        std::span<const unsigned char> left,
        Id split,
        std::span<const FaceLink> links,
        bool groupB
    )
    {
        const Id n = g.next.size();

        if (left.size() != n || split > g.starts.size())
            throw std::logic_error("Invalid material labels.");

        const Id offset = groupB ? split : 0;
        const Id count = groupB ? g.starts.size() - split : split;
        const unsigned mask = groupB ? 2u : 1u;
        Nodes sets(n);

        for (Id h = 0; h < n; ++h)
        {
            if (!(left[h] & mask))
                continue;

            sets.join(h, g.next[h]);

            if (!(h & 1) && (left[h ^ 1] & mask))
                sets.join(h, h ^ 1);
        }

        // Every directed source has its material on the left.
        std::vector<Id> side(count, n);

        for (Id i = 0; i < g.edges.size(); ++i)
        {
            const auto& e = g.edges[i];

            for (Id k = 0; k < e.useCount; ++k)
            {
                const auto& u = g.uses[e.firstUse + k];

                if ((u.source >= split) == groupB)
                    side[u.source - offset] = 2 * i + Id(u.reversed);
            }
        }

        for (Id h : side)
        {
            if (h == n || !(left[h] & mask))
                throw std::logic_error("Missing material side.");
        }

        for (const auto& link : links)
        {
            if (link.halfEdge >= n ||
                !(left[link.halfEdge] & mask))
            {
                throw std::logic_error("Invalid material link.");
            }

            sets.join(
                link.halfEdge,
                side.at(link.source)
            );
        }

        // Minimum source IDs are independent of
        // union order and cuts from the other group.
        std::vector<Id> source(n, count);

        for (Id i = 0; i < count; ++i)
        {
            auto& id = source[sets.find(side[i])];

            id = (std::min)(id, i);
        }

        for (Id h = 0; h < n; ++h)
        {
            if (left[h] & mask)
            {
                source[h] = source[sets.find(h)];

                if (source[h] == count)
                    throw std::logic_error(
                        "Unassigned material face."
                    );
            }
        }

        return source;
    }

    PlanarArrangement buildArrangement(Input segments)
    {
        PlanarArrangement out;
        splitEdges(segments, out);
        linkFaces(segments, out);
        return out;
    }
}