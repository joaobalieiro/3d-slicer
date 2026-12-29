#include "SliceLayer.hpp"

#include <algorithm>
#include <cmath>
#include <span>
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

    static SliceLayer makeLayer(
        std::shared_ptr<const SliceScene> scene,
        std::size_t index,
        std::span<SectionSweep> sweeps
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

        for (std::size_t k = 0; k < layer.scene->solids.size(); ++k)
        {
            const auto& solid = layer.scene->solids[k];
            const auto& box = solid.bounds;
            auto r = classifyRegions(!sweeps.empty() ? sweeps[k].next()
                : z < box.minimum.z || z >= box.maximum.z
                    ? MeshSection{solid.origin, z}
                    : sectionMesh(solid, z));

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

    SliceLayer sliceLayer(
        std::shared_ptr<const SliceScene> scene,
        std::size_t index
    )
    {
        return makeLayer(std::move(scene), index, {});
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
        struct VoidTracker
        {
            using Id = std::size_t;
            struct Cell
            {
                Id parent;
                double area;
                Id size = 1;
                bool bed = false, side = false;
            };
            std::vector<Cell> cells;
            VoidSection previous;

            Id find(Id i)
            {
                while (cells[i].parent != i)
                {
                    cells[i].parent = cells[cells[i].parent].parent;
                    i = cells[i].parent;
                }
                return i;
            }

            void join(Id a, Id b)
            {
                a = find(a);
                b = find(b);
                if (a == b)
                    return;
                if (cells[a].size < cells[b].size)
                    std::swap(a, b);
                cells[b].parent = a;
                cells[a].size += cells[b].size;
            }

            bool append(VoidAnalysis& out, const BooleanOverlay& map,
                        VoidSection current)
            {
                const Id k = out.offsets.size() - 1;
                const Id base = cells.size();
                for (const auto& p : current.pockets)
                    cells.push_back({cells.size(), p.area});

                if (!previous.pockets.empty() || !current.pockets.empty())
                {
                    const auto a = projectedVoids(map, current, false);
                    const auto b = projectedVoids(map, previous, true);
                    if (!a || !b)
                        return false;

                    for (Id h = 0; h < map.left.size(); ++h)
                    {
                        // Only a common open face connects adjacent voids.
                        if (map.left[h] != 0)
                            continue;
                        const Id i = (*a)[h], j = (*b)[h];
                        const bool upper = i < current.pockets.size();
                        const bool lower = j < previous.pockets.size();

                        if (k == 0)
                        {
                            if (upper)
                                cells[base + i].bed = true;
                        }
                        else if (upper && lower)
                            join(base + i, out.offsets[k - 1] + j);
                        else if (upper)
                            cells[base + i].side = true;
                        else if (lower)
                            cells[out.offsets[k - 1] + j].side = true;
                    }
                }
                out.offsets.push_back(cells.size());
                // Only corner IDs are needed for the next projection.
                for (auto& p : current.pockets)
                    p.boundaries.clear();
                previous.pockets = std::move(current.pockets);
                return true;
            }

            // A later opening can also vent earlier layers.
            std::optional<Id> finish(VoidAnalysis& out, const LayerPlan& plan)
            {
                std::vector<Id> ids(cells.size(), cells.size());
                std::vector<Integral> volumes;
                for (Id k = 0; k < plan.size(); ++k)
                {
                    const double dz = plan.at(k).thickness();
                    for (Id i = out.offsets[k]; i < out.offsets[k + 1]; ++i)
                    {
                        auto& id = ids[find(i)];
                        if (id == cells.size())
                        {
                            id = out.regions.size();
                            out.regions.push_back({k, k});
                            volumes.emplace_back();
                        }
                        out.component.push_back(id);
                        auto& r = out.regions[id];
                        r.lastLayer = k;
                        r.bed |= cells[i].bed;
                        r.side |= cells[i].side;
                        r.top |= k + 1 == plan.size();
                        if (!volumes[id].add(cells[i].area, dz))
                            return k;
                        r.volumeMm3 = volumes[id].value();
                    }
                }
                return {};
            }
        };

        struct StackTracker
        {
            std::vector<RegionSet> parts, supports;
            VoidTracker voids;

            bool bed(const SliceScene& scene)
            {
                for (const auto& solid : scene.solids)
                {
                    if (solid.bounds.minimum.z > 0 || solid.bounds.maximum.z <= 0)
                        continue;

                    auto region = classifyRegions(sectionMesh(solid, 0));
                    if (!region.area)
                        return false;
                    auto& group = solid.origin.support ? supports : parts;
                    group.push_back(std::move(region));
                }
                return true;
            }

            static void trackSupport(SupportGraph& g, const BooleanOverlay& map,
                                     std::size_t k)
            {
                using State = SupportGraph::State;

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
            }

            void append(StackMetrics& out, SliceLayer& layer)
            {
                const auto k = layer.interval.index;
                const auto failVoids = [&]
                {
                    out.voids.reset();
                    out.unresolvedVoids = k;
                    voids = {};
                };

                std::optional<VoidSection> current;
                if (out.voids)
                {
                    current = classifyVoids(layer.geometry->overlay);
                    if (!current)
                        failVoids();
                }

                const bool link = current && (!current->pockets.empty() ||
                                              !voids.previous.pockets.empty());
                if (out.support || link)
                {
                    if (k == 0 && !bed(*layer.scene))
                    {
                        if (out.support)
                        {
                            out.support.reset();
                            out.unresolvedSupport = k;
                        }
                        if (link)
                            failVoids();
                    }
                    else
                    {
                        const auto map = projectRegionsXY(
                            {layer.parts, layer.supports}, {parts, supports},
                            out.support.has_value()
                        );
                        if (out.support)
                            trackSupport(*out.support, map, k);
                        if (link && !voids.append(*out.voids, map, std::move(*current)))
                            failVoids();
                    }
                }
                if (out.voids && !link)
                    out.voids->offsets.push_back(voids.cells.size());

                parts = std::move(layer.parts);
                supports = std::move(layer.supports);
            }
        };
    }

    StackInspection inspectStack(std::shared_ptr<const SliceScene> scene,
                                 StackControl work)
    {
        work.checkpoint();
        if (!scene || scene->state()==SliceState::Invalid)
            throw std::invalid_argument("A usable capture is required.");
        StackInspection report{};
        std::vector<SectionSweep> sweeps;
        sweeps.reserve(scene->solids.size());
        for (const auto& solid : scene->solids)
        {
            work.checkpoint();
            sweeps.emplace_back(solid, scene->plan, work);
        }
        for (std::size_t i=0; i<scene->plan.size(); ++i)
        {
            work.checkpoint();
            auto layer=makeLayer(scene,i,sweeps);
            const auto& g=layer.geometry;
            if (!g || !g->parts.area || !g->supports.area || !g->overlap.area ||
                !g->total.area || !g->overlay.graph.collapsed.empty())
            {
                if (!report.unresolved) report.first=i;
                ++report.unresolved;
            }
            ++report.checked;
            work.advance(report.checked);
        }
        work.checkpoint();
        return report;
    }

    StackResult measureStack(
        std::shared_ptr<const SliceScene> scene, StackMode mode, StackControl work)
    {
        work.checkpoint();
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
        std::vector<SectionSweep> sweeps;
        sweeps.reserve(scene->solids.size());
        for (const auto& solid : scene->solids)
            sweeps.emplace_back(solid, out.plan, work);

        StackTracker tracker;
        if (mode == StackMode::WithSupport || mode == StackMode::WithDiagnostics)
            out.support.emplace();
        if (mode == StackMode::WithVoids || mode == StackMode::WithDiagnostics)
            out.voids.emplace();

        Integral parts;
        Integral supports;
        Integral overlap;
        Integral added;
        Integral total;
        Integral height;

        for (std::size_t i = 0; i < out.plan.size(); ++i)
        {
            work.checkpoint();
            auto layer = makeLayer(scene, i, sweeps);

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

            if (out.support || out.voids)
                tracker.append(out, layer);
            work.advance(i+1);
        }

        if (out.voids)
        {
            out.unresolvedVoids = tracker.voids.finish(*out.voids, out.plan);
            if (out.unresolvedVoids)
                out.voids.reset();
        }

        out.sampledHeightMm = height.value();

        out.partsMm3 = parts.value();

        out.supportsMm3 = supports.value();

        out.overlapMm3 = overlap.value();

        out.addedMm3 = added.value();

        out.totalMm3 = total.value();
        work.checkpoint();

        return out;
    }
}