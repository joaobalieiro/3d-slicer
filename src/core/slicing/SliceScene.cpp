#include "SliceScene.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <set>
#include <stdexcept>
#include <utility>

#include "geometry/MeshTopology.hpp"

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
            const scene::ObjectState& object)
        {
            const scene::AffineMap map(object.transform());
            const auto& local = object.mesh();
            auto world = std::make_shared<geometry::Mesh>();
            world->reserveFaces(local.faceCount());

            // Keep both index spaces intact, including unused OBJ vertices.
            // Only surfaceBounds(), never the full vertex box, drives the plan.
            for (const auto& vertex : local.vertices())
            {
                world->addVertex(map.point(vertex));
            }
            for (const auto& face : local.faces())
            {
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

        void inspectMesh(const SliceSolid& solid, Diagnostics& diagnostics,
                         const geometry::Mesh* local)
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

            const auto topology = geometry::analyzeTopology(mesh);
            const auto report = [&](SliceIssue issue, std::size_t count)
            {
                if (count) diagnostics.push_back({issue, source, {}, count});
            };
            report(SliceIssue::OpenBoundary, topology.boundaryEdgeCount);
            report(SliceIssue::NonManifoldEdge, topology.nonManifoldEdgeCount);
            report(SliceIssue::InconsistentWinding,
                   topology.inconsistentWindingEdgeCount);

            // Two opposite copies of a triangle can pass every edge count.
            // For a two-face edge compare its two triangles once, via the
            // first edge of the lower face ID. Higher incidence is already
            // diagnosed as non-manifold. No second hash table is needed.
            SliceDiagnostic duplicate{SliceIssue::DuplicateFace, source, {}, 0};
            for (std::size_t i = 0; i < mesh.faceCount(); ++i)
            {
                const auto& edges = topology.faceEdges[i];
                if (!edges) continue;
                const auto& pair = topology.edges[edges->front()].incidences;
                if (pair.size() != 2) continue;
                const auto other = pair[0].faceIndex == i
                    ? pair[1].faceIndex : pair[0].faceIndex;
                if (other <= i) continue;
                const auto& a = mesh.faces()[i].indices;
                const auto& b = mesh.faces()[other].indices;
                if (std::is_permutation(a.begin(), a.end(), b.begin(), b.end()))
                {
                    recordFace(duplicate, other);
                }
            }
            if (duplicate.count) diagnostics.push_back(duplicate);
        }
    }

    std::shared_ptr<const SliceScene> captureSliceScene(
        std::span<const SlicePart> parts,
        const scene::SceneState& session,
        double height,
        std::uint64_t revision)
    {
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
            inspectMesh(solid, diagnostics, local);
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
                    append({owner, worldCopy(part.object), *surface}, &part.object.mesh());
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
        return finish();
    }
}