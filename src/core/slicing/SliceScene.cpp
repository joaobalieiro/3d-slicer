#include "SliceScene.hpp"
#include "BooleanRegions.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <numeric>
#include <set>
#include <stdexcept>
#include <utility>

#include <cstdint>

namespace slicer::slicing
{
    LayerPlan::LayerPlan(double top, double height) noexcept
        : m_top(top), m_height(height)
    {
        if (!std::isfinite(height) || height <= 0.0)
        {
            return;
        }
        if (!std::isfinite(top) || top <= 0.0)
        {
            m_status = PlanStatus::InvalidTop;
            return;
        }

        // The first value outside the unsigned index range is a power of two.
        // Casting SIZE_MAX to double can round it UP to that same power.
        const double ratio = top / height;
        const double indexLimit = std::ldexp(
            1.0, std::numeric_limits<std::size_t>::digits
        );
        if (!std::isfinite(ratio) || ratio >= indexLimit)
        {
            m_status = PlanStatus::IndexOverflow;
            return;
        }

        // The largest spacing below the top bounds the spacing everywhere
        // in the stack. Each full interval needs room for an interior sample.
        const double spacing = top - std::nextafter(top, 0.0);
        if (height < top && height < 2.0 * spacing)
        {
            m_status = PlanStatus::InsufficientPrecision;
            return;
        }

        // A quotient just above an integer can create a phantom layer.
        // Compare in mm, accepting at most one representable step of error.
        // Keep at least one interval even when top / height underflows.
        auto count = static_cast<std::size_t>(ratio);
        const double covered = static_cast<double>(count) * height;
        if (count == 0 ||
            (covered < top && std::nextafter(covered, top) < top))
        {
            if (count == (std::numeric_limits<std::size_t>::max)())
            {
                m_status = PlanStatus::IndexOverflow;
                return;
            }
            ++count;
        }

        const double lastLower = static_cast<double>(count - 1) * height;
        const double sample = std::midpoint(lastLower, top);
        if (!(lastLower < sample && sample < top))
        {
            m_status = PlanStatus::InsufficientPrecision;
            return;
        }

        m_count = count;
        m_status = PlanStatus::Ready;
    }

    LayerInterval LayerPlan::at(std::size_t index) const
    {
        if (index >= m_count)
        {
            throw std::out_of_range("Layer index outside the plan.");
        }

        // Never accumulate nominal increments or compute an overflowing
        // nominal upper bound for the last partial interval.
        const double lower = static_cast<double>(index) * m_height;
        const double upper = index + 1 == m_count
            ? m_top
            : static_cast<double>(index + 1) * m_height;

        return {index, lower, upper, std::midpoint(lower, upper)};
    }

    SliceState SliceScene::state() const noexcept
    {
        if (!bounds || plan.status() != PlanStatus::Ready)
        {
            return SliceState::Invalid;
        }
        return diagnostics.empty() ? SliceState::Ready : SliceState::InspectionOnly;
    }

    namespace
    {
        using Diagnostics = std::vector<SliceDiagnostic>;

        std::shared_ptr<const geometry::Mesh> worldCopy(
            const scene::ObjectState& object, std::stop_token stop = {})
        {
            const scene::AffineMap map(object.transform());
            const auto& local = object.mesh();
            auto world = std::make_shared<geometry::Mesh>();
            world->reserveVertices(local.vertexCount());
            world->reserveFaces(local.faceCount());

            // Keep both index spaces intact, including unused OBJ vertices.
            // Only surfaceBounds(), never the full vertex box, drives the plan.
            for (const auto& vertex : local.vertices())
            {
                if ((world->vertexCount() & 16383u) == 0 && stop.stop_requested()) return {};
                world->addVertex(map.point(vertex));
            }
            for (const auto& face : local.faces())
            {
                if ((world->faceCount() & 16383u) == 0 && stop.stop_requested()) return {};
                const auto& v = face.indices;
                world->addFace(v[0], v[1], v[2]);
            }
            return world;
        }

        void recordFace(SliceDiagnostic& issue, std::size_t face)
        {
            if (issue.count == 0) issue.face = face;
            ++issue.count;
        }

        // Capture only needs counts and the original duplicate witness.
        // Bucket each directed occurrence by the smaller vertex. Store
        // (larger vertex, 3 * face + corner) in one contiguous array.
        template<class Index>
        void inspectEdges(const geometry::Mesh& mesh, const SliceOrigin& source,
                          Diagnostics& diagnostics, const StackControl& work)
        {
            struct Link { Index high, corner; };
            const auto& faces = mesh.faces();
            std::vector<Index> offsets(mesh.vertexCount()+1);
            const auto visit = [&](auto use)
            {
                for (std::size_t i=0; i<faces.size(); ++i)
                {
                    if ((i & 16383u)==0) work.checkpoint();
                    const auto& t = faces[i].indices;
                    if (t[0]==t[1] || t[0]==t[2] || t[1]==t[2]) continue;
                    for (unsigned e=0; e<3; ++e)
                    {
                        auto a=t[e], b=t[(e+1)%3];
                        if (a>b) std::swap(a,b);
                        use(a, static_cast<Index>(b), static_cast<Index>(3*i+e));
                    }
                }
            };
            visit([&](std::size_t a, Index, Index){ ++offsets[a]; });
            Index total=0;
            for (std::size_t i=0; i<offsets.size(); ++i)
            {
                if ((i & 65535u)==0) work.checkpoint();
                total += offsets[i];
                offsets[i] = total;
            }
            std::vector<Link> links(total);
            // Filling from the end turns each end offset into a start.
            visit([&](std::size_t a, Index b, Index c)
            {
                links[--offsets[a]] = {b,c};
            });

            std::size_t open=0, nonManifold=0, winding=0;
            SliceDiagnostic duplicate{SliceIssue::DuplicateFace, source, {}, 0};
            std::size_t firstDuplicate = faces.size();
            for (std::size_t a=0; a<mesh.vertexCount(); ++a)
            {
                if ((a & 8191u)==0) work.checkpoint();
                const auto begin=offsets[a], end=offsets[a+1];
                if (begin==end) continue;
                std::sort(links.begin()+begin, links.begin()+end,
                          [](Link x, Link y) { return x.high<y.high; });
                for (std::size_t i=begin, j; i<end; i=j)
                {
                    j=i+1;
                    while (j<end && links[j].high==links[i].high) ++j;
                    if (j-i==1) { ++open; continue; }
                    if (j-i>2) { ++nonManifold; continue; }
                    auto u=links[i].corner, v=links[i+1].corner;
                    if (u>v) std::swap(u,v);
                    const auto& left=faces[u/3].indices;
                    const auto& right=faces[v/3].indices;
                    winding += (left[u%3]==a)==(right[v%3]==a);
                    // Match the full report's convention: visit the lower
                    // face ID's first edge only, in original face order.
                    if (u%3==0 && left[2]==right[(v%3+2)%3])
                    {
                        ++duplicate.count;
                        if (u/3<firstDuplicate)
                        {
                            firstDuplicate=u/3;
                            duplicate.face=v/3;
                        }
                    }
                }
            }
            const auto report = [&](SliceIssue issue, std::size_t count)
            {
                if (count) diagnostics.push_back({issue, source, {}, count});
            };
            report(SliceIssue::OpenBoundary,open);
            report(SliceIssue::NonManifoldEdge,nonManifold);
            report(SliceIssue::InconsistentWinding,winding);
            if (duplicate.count) diagnostics.push_back(duplicate);
        }

        void inspectMesh(const SliceSolid& solid, Diagnostics& diagnostics,
                         const geometry::Mesh* local, const StackControl& work)
        {
            const auto& mesh = *solid.mesh;
            const auto source = solid.origin;

            // Check zero area separately: topology only sees vertex indices.
            // Aggregate counts so a broken mesh does not allocate one message
            // for every bad face. No welding or repair is performed here.
            SliceDiagnostic flat{SliceIssue::DegenerateFace, source, {}, 0};
            SliceDiagnostic overflow{SliceIssue::NumericOverflow, source, {}, 0};
            for (std::size_t i = 0; i < mesh.faceCount(); ++i)
            {
                try
                {
                    if ((i & 16383u)==0) work.checkpoint();
                    // Rotation can make collinear points appear noncollinear
                    // after rounding. An invertible pose preserves exact rank.
                    const double area = geometry::faceArea(mesh, i);
                    const double original = local ? geometry::faceArea(*local, i) : area;
                    if (std::isfinite(area) && std::isfinite(original))
                    {
                        if (area == 0.0 || original == 0.0) recordFace(flat, i);
                        continue;
                    }
                }
                catch (const std::overflow_error&)
                {
                    // Non-finite edge differences and cross products.
                }
                recordFace(overflow, i);
            }
            if (flat.count) diagnostics.push_back(flat);
            if (overflow.count) diagnostics.push_back(overflow);

            work.checkpoint();
            constexpr auto limit = (std::numeric_limits<std::uint32_t>::max)();
            if (mesh.faceCount() <= limit/3 && mesh.vertexCount() <= limit)
                inspectEdges<std::uint32_t>(mesh,source,diagnostics,work);
            else
                inspectEdges<std::size_t>(mesh,source,diagnostics,work);
        }
    }

    std::shared_ptr<const SliceScene> captureSliceScene(
        std::span<const SlicePart> parts,
        const scene::SceneState& session,
        double height,
        std::uint64_t revision, StackControl work)
    {
        work.checkpoint();
        const auto volume = session.printVolume();
        std::vector<SliceSolid> solids;
        std::optional<geometry::AABB> bounds;
        Diagnostics diagnostics;

        const auto finish = [&]()
        {
            const double top = bounds ? bounds->maximum.z : 0.0;
            return std::make_shared<const SliceScene>(SliceScene{
                revision, volume, std::move(solids), bounds,
                LayerPlan(top, height), std::move(diagnostics)
            });
        };

        if (!volume) diagnostics.push_back({SliceIssue::MissingVolume});
        if (parts.empty()) diagnostics.push_back({SliceIssue::NoParts});

        // An ambiguous origin would make every downstream face ID unreliable.
        std::set<PartId> ids;
        for (const auto& part : parts)
        {
            if (!ids.insert(part.id).second)
            {
                diagnostics.push_back({SliceIssue::DuplicatePartId, SliceOrigin{part.id}});
                return finish();
            }
        }

        const auto append = [&](SliceSolid solid, const geometry::Mesh* local)
        {
            if (volume)
            {
                const auto check = volume->check(solid.bounds);
                if (!check.inside()) diagnostics.push_back({check, solid.origin});
            }
            inspectMesh(solid, diagnostics, local, work);
            if (!bounds)
            {
                bounds = solid.bounds;
            }
            else
            {
                bounds->include(solid.bounds.minimum);
                bounds->include(solid.bounds.maximum);
            }
            solids.push_back(std::move(solid));
        };

        for (const auto& part : parts)
        {
            const SliceOrigin owner{part.id};
            const auto surface = part.object.surfaceBounds();
            if (!surface)
            {
                diagnostics.push_back({SliceIssue::NoFaces, owner});
            }
            else
            {
                try
                {
                    work.checkpoint();
                    auto mesh = worldCopy(part.object,work.stop);
                    work.checkpoint();
                    const bool unchanged = part.object.transform().modelMatrix().elements()
                                         == math::identity().elements();
                    append({owner, std::move(mesh), *surface},
                           unchanged ? nullptr : &part.object.mesh());
                }
                catch (const std::overflow_error&)
                {
                    diagnostics.push_back({SliceIssue::NumericOverflow, owner});
                }
            }

            // Phase 3 checks a support against its own part and collection.
            // A future multi-part scene also needs cross-collection checks.
            if (parts.size() > 1 && !part.supports.items().empty())
            {
                diagnostics.push_back({SliceIssue::CrossPartSupportChecksPending, owner});
            }

            for (const auto& [id, support] : part.supports.items())
            {
                work.checkpoint();
                const SliceOrigin source{part.id, id};
                const auto body = support.evaluate(part.object, session);
                if (!body.placement.ready())
                {
                    diagnostics.push_back({body.placement.status, source});
                    continue;
                }
                if (!body.ready())
                {
                    diagnostics.push_back({body.status, source});
                    continue;
                }

                const auto path = part.supports.status(id, part.object, session);
                if (path != scene::Support::Approach::Clear)
                {
                    diagnostics.push_back({path, source});
                    continue;
                }

                // Already in world coordinates. Retain the immutable mesh,
                // never a reference to the support or its mutable cache.
                append({source, body.mesh, body.bounds}, nullptr);
            }
        }
        work.checkpoint();
        return finish();
    }

    namespace
    {
        // Use an interior chord instead of a centroid, which can fall in a hole.
        // All boundaries of this connected material component participate.
        std::optional<Point2> islandInterior(const std::vector<Segment2>& edges)
        {
            if (edges.empty()) return {};
            double low = edges.front().from.y, high = low;
            for (const auto& e : edges)
            {
                low = (std::min)(low, e.from.y);
                high = (std::max)(high, e.from.y);
            }
            if (!(low < high)) return {};
            const double mid = std::midpoint(low, high);
            double a = low, b = high;
            for (const auto& e : edges)
            {
                if (e.from.y <= mid) a = (std::max)(a, e.from.y);
                else b = (std::min)(b, e.from.y);
            }
            // Avoid vertices on the ray and keep the chord near mid-height.
            const double y = a < mid && mid < b ? mid : std::midpoint(a, b);
            if (!(a < y && y < b)) return {};
            std::vector<double> hits;
            for (const auto& [p, q] : edges)
            {
                if ((p.y > y) == (q.y > y)) continue;
                const double x = std::lerp(p.x, q.x, (y - p.y) / (q.y - p.y));
                if (!std::isfinite(x)) return {};
                hits.push_back(x);
            }
            if (hits.size() % 2) return {};
            std::sort(hits.begin(), hits.end());
            std::optional<Point2> best;
            double width = 0;
            for (std::size_t i = 1; i < hits.size(); i += 2)
            {
                const double x = std::midpoint(hits[i - 1], hits[i]);
                const double span = hits[i] - hits[i - 1];
                if (span > width && hits[i - 1] < x && x < hits[i])
                {
                    width = span;
                    best = Point2{x, y};
                }
            }
            return best;
        }

        void collectIslands(const scene::ObjectState& object, const BooleanOverlay& map,
                            std::size_t layer, double previous, double z, IslandReport& out)
        {
            if (!map.graph.collapsed.empty())
            {
                ++out.unresolvedLayers;
                return;
            }

            // Exactly the open-face criterion used by the layer support graph.
            // Point and line contacts do not establish positive overlap.
            std::vector<bool> covered(map.firstB);
            for (std::size_t h = 0; h < map.left.size(); ++h)
                if (map.left[h] == 3) covered.at(map.material.at(h)) = true;

            std::map<std::size_t, std::vector<Segment2>> outlines;
            const auto& graph = map.graph;
            for (std::size_t h = 0; h < map.left.size(); ++h)
            {
                if (!(map.left[h] & 1) || (map.left[h ^ 1] & 1)) continue;
                const auto id = map.material.at(h);
                if (!covered.at(id))
                    outlines[id].push_back({graph.vertices.at(graph.origin(h)),
                                            graph.vertices.at(graph.origin(h ^ 1))});
            }
            for (const auto& entry : outlines)
            {
                const auto xy = islandInterior(entry.second);
                if (xy)
                {
                    // Shoot from the preceding sample, never from below the whole
                    // model. A lower shell must not steal an internal contact.
                    const auto target = scene::SupportAnchor::pick(object, {
                        {xy->x, xy->y, previous}, {0, 0, 1},
                        std::nextafter(z - previous, (std::numeric_limits<double>::max)())
                    });
                    if (target)
                    {
                        const auto point = target->worldPoint(object);
                        if (point && point->z > 0)
                        {
                            out.points.push_back({layer, *target, *point});
                            continue;
                        }
                    }
                }
                ++out.unresolvedPoints;
            }
        }
    }

    namespace
    {
        // Only a strictly interior witness can certify positive area.
        // Reject roundoff-sized distances to the boundary, including vertices.
        bool containsSample(const RegionSet& r, Point2 p)
        {
            const double eps = 128 * std::numeric_limits<double>::epsilon() *
                (std::max)({1.0, std::abs(p.x), std::abs(p.y)});
            bool inside = false;
            for (const auto& edge : r.contours.section.segments)
            {
                const auto& a = edge.from;
                const auto& b = edge.to;
                const double dx = b.x-a.x, dy = b.y-a.y;
                const double cross = dx*(p.y-a.y) - dy*(p.x-a.x);
                if (!std::isfinite(cross)) return false;
                if (std::abs(cross) <= eps*(std::abs(dx)+std::abs(dy)) &&
                    p.x >= (std::min)(a.x,b.x)-eps && p.x <= (std::max)(a.x,b.x)+eps &&
                    p.y >= (std::min)(a.y,b.y)-eps && p.y <= (std::max)(a.y,b.y)+eps)
                    return false;
                if ((a.y > p.y) != (b.y > p.y) && (cross > 0) == (dy > 0))
                    inside = !inside;
            }
            return inside;
        }

        // For a single closed shaft, the middle of the common bounds
        // is often interior to both sections, even on coincident edges.
        bool continuous(const RegionSet& low, const RegionSet& high)
        {
            if (!low.area || !high.area || *low.area <= 0 || *high.area <= 0)
                return false;
            if (low.contours.loops.size()==1 && high.contours.loops.size()==1)
            {
                const auto bounds = [](const RegionSet& r)
                {
                    const auto& edges = r.contours.section.segments;
                    const auto a = edges.front().from;
                    geometry::AABB box{{a.x,a.y,0},{a.x,a.y,0}};
                    for (const auto& e : edges) box.include({e.from.x,e.from.y,0});
                    return box;
                };
                const auto a = bounds(low), b = bounds(high);
                const Point2 mid{
                    std::midpoint((std::max)(a.minimum.x,b.minimum.x),
                                  (std::min)(a.maximum.x,b.maximum.x)),
                    std::midpoint((std::max)(a.minimum.y,b.minimum.y),
                                  (std::min)(a.maximum.y,b.maximum.y))};
                if (containsSample(low, mid) && containsSample(high, mid)) return true;
            }
            const auto map = projectRegionsXY({std::span(&high,1)}, {std::span(&low,1)});
            if (!map.graph.collapsed.empty() || map.left.empty()) return false;
            std::vector<bool> covered(map.firstB);
            for (std::size_t h=0; h<map.left.size(); ++h)
                if (map.left[h]==3) covered.at(map.material.at(h)) = true;
            for (std::size_t h=0; h<map.left.size(); ++h)
                if ((map.left[h]&1) && !(map.left[h^1]&1) &&
                    !covered.at(map.material.at(h))) return false;
            return std::find(covered.begin(),covered.end(),true) != covered.end();
        }
    }

    bool reachesIsland(const scene::SupportResult& body, const LayerPlan& plan,
                       const MeshIsland& target, std::stop_token stop)
    {
        if (!body.ready() || body.aboveContact() || stop.stop_requested() ||
            plan.status()!=PlanStatus::Ready || target.layer>=plan.size()) return false;
        try
        {
            const SliceSolid solid{{1,1}, body.mesh, body.bounds};
            auto lower = classifyRegions(sectionMesh(solid,0));
            SectionSweep sweep(solid,plan);
            for (std::size_t i=0; i<target.layer; ++i)
            {
                if (stop.stop_requested()) return false;
                auto upper = classifyRegions(sweep.next());
                if (!continuous(lower,upper)) return false;
                lower = std::move(upper);
            }
            return lower.area && *lower.area>0 &&
                   containsSample(lower,{target.point.x,target.point.y});
        }
        catch (const std::logic_error&) { return false; }
        catch (const std::overflow_error&) { return false; }
    }

    IslandReport findMeshIslands(const scene::ObjectState& object,
                                std::span<const SliceSolid> supports,
                                double height, std::stop_token stop)
    {
        const auto bounds = object.surfaceBounds();
        if (!bounds) throw std::invalid_argument("No model faces to inspect.");
        const LayerPlan plan(bounds->maximum.z, height);
        if (plan.status() != PlanStatus::Ready)
            throw std::invalid_argument("Check layer height and model position above the bed.");

        IslandReport out;
        out.layers = plan.size();
        const auto cancelled = [&]
        {
            out.points.clear();
            out.cancelled = true;
            return std::move(out);
        };
        if (stop.stop_requested()) return cancelled();
        const SliceSolid part{{1}, worldCopy(object, stop), *bounds};
        if (stop.stop_requested()) return cancelled();
        SectionSweep sweep(part, plan);
        std::vector<SectionSweep> cursors;
        std::vector<RegionSet> feet;
        cursors.reserve(supports.size());
        feet.reserve(supports.size());
        for (const auto& support : supports)
        {
            if (stop.stop_requested()) return cancelled();
            cursors.emplace_back(support, plan);
            feet.push_back(classifyRegions(sectionMesh(support, 0)));
        }

        auto lower = classifyRegions(bounds->minimum.z > 0
            ? MeshSection{part.origin, 0} : sectionMesh(part, 0));
        for (std::size_t k = 0; k < plan.size(); ++k)
        {
            if (stop.stop_requested()) return cancelled();
            auto upper = classifyRegions(sweep.next());
            if (!upper.area || !lower.area || std::any_of(feet.begin(), feet.end(),
                    [](const auto& r) { return !r.area; }))
            {
                ++out.unresolvedLayers;
            }
            else if (*upper.area > 0)
            {
                try
                {
                    // Only part regions can create markers. Saved support material
                    // counts as coverage only on the preceding plane.
                    const auto map = projectRegionsXY(
                        {std::span(&upper, 1)}, {std::span(&lower, 1), feet});
                    collectIslands(object, map, k, lower.contours.section.z,
                                   upper.contours.section.z, out);
                }
                catch (const std::logic_error&)
                {
                    ++out.unresolvedLayers;
                }
                catch (const std::overflow_error&)
                {
                    ++out.unresolvedLayers;
                }
            }
            lower = std::move(upper);
            if (k + 1 < plan.size())
                for (std::size_t i = 0; i < feet.size(); ++i)
                    feet[i] = classifyRegions(cursors[i].next());
        }
        return out;
    }
}