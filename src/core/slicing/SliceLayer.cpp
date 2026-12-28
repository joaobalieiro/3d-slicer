#include "SliceLayer.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace slicer::slicing
{
    std::optional<LayerAreas> SliceLayer::areas() const noexcept
    {
        if (!geometry || !scene || scene->state() != SliceState::Ready)
            return {};

        const auto& g = *geometry;

        if (!g.parts.area || !g.supports.area ||
            !g.overlap.area || !g.total.area)
            return {};

        return LayerAreas{
            *g.parts.area,
            *g.supports.area,
            *g.overlap.area,
            *g.total.area
        };
    }

    LayerSource SliceLayer::source(std::size_t id) const
    {
        if (!geometry || id >= geometry->overlay.graph.starts.size())
            throw std::out_of_range("Unknown layer source.");

        // Repeated ends represent empty sections.
        // Skip them in one search.
        const auto& ends = geometry->ends;

        const auto it = std::upper_bound(
            ends.begin(),
            ends.end(),
            id
        );

        const auto i = static_cast<std::size_t>(
            it - ends.begin()
        );

        const auto& r = i < parts.size()
            ? parts.at(i)
            : supports.at(i - parts.size());

        const auto& s = r.contours.section;

        const auto offset = i ? ends[i - 1] : 0;

        return {
            s.origin,
            s.segments.at(id - offset).face
        };
    }

    namespace
    {
        void findContacts(ContactMap& g)
        {
            const auto& graph = g.overlay.graph;

            if (g.overlay.firstB == 0 ||
                g.overlay.firstB == graph.starts.size())
                return;

            const auto& left = g.overlay.left;

            std::vector<bool> seen(graph.vertices.size());

            using Kind = LayerContact::Kind;

            // Walk all sectors at each exact vertex,
            // including high valence.
            for (std::size_t first = 0; first < left.size(); ++first)
            {
                const auto v = graph.origin(first);

                if (seen[v])
                    continue;

                seen[v] = true;

                bool part = false;
                bool support = false;
                bool overlap = false;
                bool edge = false;

                auto h = first;

                do
                {
                    const auto a = left[h];
                    const auto b = left[h ^ 1];

                    part |= a == 1;
                    support |= a == 2;
                    overlap |= a == 3;

                    // Report each shared fragment once,
                    // suppress both endpoints.
                    if (a == 1 && b == 2)
                        g.contacts.push_back({Kind::Edge, h});

                    edge |= (a == 1 && b == 2) ||
                            (a == 2 && b == 1);

                    h = graph.next[h ^ 1];
                }
                while (h != first);

                if (part && support && !overlap && !edge)
                    g.contacts.push_back({Kind::Point, first});
            }
        }
    }

    SliceLayer sliceLayer(
        std::shared_ptr<const SliceScene> scene,
        std::size_t index
    )
    {
        if (!scene || scene->state() == SliceState::Invalid)
            throw std::invalid_argument(
                "Expected a usable slice scene."
            );

        const auto interval = scene->plan.at(index);

        const double z = interval.plane;

        SliceLayer layer{
            std::move(scene),
            interval
        };

        bool complete = true;

        for (const auto& solid : layer.scene->solids)
        {
            // Match the half-open rule of sectionMesh
            // without scanning inactive faces.
            const auto& box = solid.bounds;

            auto r = classifyRegions(
                z < box.minimum.z || z >= box.maximum.z
                    ? MeshSection{solid.origin, z}
                    : sectionMesh(solid, z)
            );

            complete &= r.area.has_value();

            auto& group = solid.origin.support
                ? layer.supports
                : layer.parts;

            group.push_back(std::move(r));
        }

        if (!complete)
            return layer;

        auto& g = layer.geometry.emplace();

        g.overlay = buildBooleanOverlay(
            layer.parts,
            layer.supports
        );

        g.ends.reserve(layer.scene->solids.size());

        std::size_t end = 0;

        for (const auto* group : {&layer.parts, &layer.supports})
        {
            for (const auto& r : *group)
            {
                end += r.contours.section.segments.size();

                g.ends.push_back(end);
            }
        }

        g.parts = selectBoolean(
            g.overlay,
            BooleanOp::GroupA
        );

        g.supports = selectBoolean(
            g.overlay,
            BooleanOp::GroupB
        );

        g.overlap = selectBoolean(
            g.overlay,
            BooleanOp::Intersection
        );

        g.total = selectBoolean(
            g.overlay,
            BooleanOp::Union
        );

        findContacts(g);

        return layer;
    }

    LayerTransition::Coverage LayerTransition::coverage() const noexcept
    {
        if (!covered.area || !exposed.area)
            return Coverage::Unresolved;

        if (*covered.area == 0)
        {
            return *exposed.area == 0
                ? Coverage::Empty
                : Coverage::NoOverlap;
        }

        return *exposed.area == 0
            ? Coverage::Full
            : Coverage::Partial;
    }

    LayerTransition compareLayers(
        const SliceLayer& lower,
        const SliceLayer& upper
    )
    {
        if (!lower.scene ||
            lower.scene != upper.scene ||
            upper.interval.index == 0 ||
            lower.interval.index != upper.interval.index - 1 ||
            lower.interval.upper != upper.interval.lower)
        {
            throw std::invalid_argument(
                "Expected adjacent layers of the same scene."
            );
        }

        LayerTransition result;

        result.revision = upper.scene->revision;

        result.upperIndex = upper.interval.index;

        if (!lower.areas() || !upper.areas())
            return result;

        // Use original segments instead of
        // reusing rounded intersections.
        result.overlay = projectRegionsXY(
            {upper.parts, upper.supports},
            {lower.parts, lower.supports}
        );

        result.covered = selectBoolean(
            result.overlay,
            BooleanOp::Intersection
        );

        result.exposed = selectBoolean(
            result.overlay,
            BooleanOp::DifferenceAB
        );

        findContacts(result);

        if (result.coverage() ==
            LayerTransition::Coverage::Unresolved)
        {
            return result;
        }

        const auto& map = result.overlay;

        std::vector<std::size_t> index(
            map.firstB,
            map.firstB
        );

        // Each oriented loop borders exactly
        // one upper material component.
        const auto collect = [&](
            const BooleanResult& selection,
            auto field
        )
        {
            for (
                std::size_t i = 0;
                i < selection.loops.size();
                ++i
            )
            {
                const auto h =
                    selection.loops[i].path.at(0);

                const auto source = map.material.at(h);

                auto& id = index.at(source);

                if (id == map.firstB)
                {
                    id = result.regions.size();

                    result.regions.push_back({source});
                }

                (result.regions[id].*field).push_back(i);
            }
        };

        collect(
            result.covered,
            &LayerTransition::Region::coveredLoops
        );

        collect(
            result.exposed,
            &LayerTransition::Region::exposedLoops
        );

        return result;
    }

    namespace
    {
        // Neumaier summation for nonnegative
        // midpoint contributions.
        struct Integral
        {
            double sum = 0;
            double correction = 0;

            double value() const noexcept
            {
                return sum + correction;
            }

            bool add(double area, double dz) noexcept
            {
                if (area == 0)
                    return true;

                const double term = area * dz;

                const double next = sum + term;

                if (!(term > 0) ||
                    !std::isnormal(term) ||
                    !std::isfinite(next))
                {
                    return false;
                }

                correction += sum >= term
                    ? (sum - next) + term
                    : (term - next) + sum;

                sum = next;

                return std::isfinite(value());
            }
        };
    }

    namespace
    {
        struct SupportTracker
        {
            std::vector<RegionSet> parts, supports;

            bool append(SupportGraph& g, SliceLayer& layer)
            {
                using State = SupportGraph::State;
                const auto k = layer.interval.index;

                // A model may start above Z = 0 yet intersect the first sample.
                if (k == 0)
                {
                    for (const auto& solid : layer.scene->solids)
                    {
                        if (solid.bounds.minimum.z > 0 || solid.bounds.maximum.z <= 0)
                            continue;

                        auto region = classifyRegions(sectionMesh(solid, 0));
                        if (!region.area)
                            return false;

                        auto& group = solid.origin.support ? supports : parts;
                        group.push_back(std::move(region));
                    }
                }

                const auto map = projectRegionsXY(
                    {layer.parts, layer.supports}, {parts, supports}
                );

                // Bucket half-edges by upper region in linear time.
                using Id = std::size_t;
                const Id end = map.left.size();
                std::vector<Id> head(map.firstB, end), next(end);
                for (Id h = 0; h < end; ++h)
                {
                    if (map.left[h] & 1)
                        next[h] = std::exchange(head.at(map.material[h]), h);
                }

                const Id base = g.nodes.size();
                struct Entry { Id node, stamp; };
                std::vector<Entry> previous;
                if (k > 0)
                {
                    const Id count = map.graph.starts.size() - map.firstB;
                    previous.resize(count, {base, 0});
                    for (Id j = g.offsets.at(k - 1); j < base; ++j)
                        previous.at(g.nodes[j].source).node = j;
                }

                for (Id src = 0; src < head.size(); ++src)
                {
                    if (head[src] == end)
                        continue;

                    const Id first = g.parents.size();
                    auto state = State::Island;
                    for (Id h = head[src]; h != end; h = next[h])
                    {
                        // A shared open face proves positive overlap without
                        // measuring rounded slivers. Edges and points do not.
                        if (map.left[h] != 3)
                            continue;
                        if (k == 0)
                        {
                            state = State::Bed;
                            break;
                        }

                        auto& p = previous.at(map.lowerMaterial.at(h));
                        if (p.node == base)
                            throw std::logic_error("Missing previous region.");

                        // Several faces may link the same pair of regions.
                        if (p.stamp == src + 1)
                            continue;
                        p.stamp = src + 1;
                        g.parents.push_back(p.node);
                        if (g.nodes[p.node].grounded())
                            state = State::Connected;
                        else if (state == State::Island)
                            state = State::Floating;
                    }

                    g.nodes.push_back({src, first, g.parents.size() - first, state});
                }

                g.offsets.push_back(g.nodes.size());
                // Retain only the raw sections for the next projection.
                parts = std::move(layer.parts);
                supports = std::move(layer.supports);
                return true;
            }
        };
    }

    StackResult measureStack(
        std::shared_ptr<const SliceScene> scene, StackMode mode
    )
    {
        using Reason = StackFailure::Reason;

        if (!scene || scene->state() == SliceState::Invalid)
            return StackFailure{Reason::InvalidScene};

        if (scene->state() == SliceState::InspectionOnly)
            return StackFailure{Reason::InspectionOnly};

        StackMetrics out{
            scene->revision,
            scene->plan
        };

        out.layers.reserve(out.plan.size());
        SupportTracker tracker;
        if (mode == StackMode::WithSupport)
            out.support.emplace();

        Integral parts;
        Integral supports;
        Integral overlap;
        Integral added;
        Integral total;
        Integral height;

        for (std::size_t i = 0; i < out.plan.size(); ++i)
        {
            auto layer = sliceLayer(scene, i);

            if (!layer.geometry)
                return StackFailure{Reason::InvalidSection, i};

            const auto a = layer.areas();

            if (!a)
                return StackFailure{Reason::UnresolvedArea, i};

            // Measure S minus P directly to avoid
            // subtracting close volumes.
            double extra = a->supports;

            if (a->overlap > 0)
            {
                const auto area = selectBoolean(
                    layer.geometry->overlay,
                    BooleanOp::DifferenceBA
                ).area;

                if (!area)
                    return StackFailure{Reason::UnresolvedArea, i};

                extra = *area;
            }

            const double dz = layer.interval.thickness();

            if (!parts.add(a->parts, dz) ||
                !supports.add(a->supports, dz) ||
                !overlap.add(a->overlap, dz) ||
                !added.add(extra, dz) ||
                !total.add(a->total, dz) ||
                (a->total > 0 && !height.add(1.0, dz)))
            {
                return StackFailure{Reason::NumericRange, i};
            }

            out.layers.push_back(*a);

            if (out.support && !tracker.append(*out.support, layer))
            {
                out.support.reset();
                out.unresolvedSupport = i;
                tracker = {};
            }
        }

        out.sampledHeightMm = height.value();

        out.partsMm3 = parts.value();

        out.supportsMm3 = supports.value();

        out.overlapMm3 = overlap.value();

        out.addedMm3 = added.value();

        out.totalMm3 = total.value();

        return out;
    }
}