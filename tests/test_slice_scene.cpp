#include "ImportTestSupport.hpp"
#include "geometry/MeshPrimitives.hpp"
#include "slicing/SliceScene.hpp"
#include "geometry/MeshTopology.hpp"
#include "scene/PoseHistory.hpp"
#include "slicing/SliceLayer.hpp"

#include <random>
#include <algorithm>

#include <limits>
#include <numbers>

namespace
{
    using namespace slicer;
    using namespace slicer::scene;
    using namespace slicer::slicing;
    using tests::matchesScalar;
    using tests::matchesVector;

    using Snapshot = std::shared_ptr<const SliceScene>;

    SceneState limits()
    {
        SceneState state;
        state.applyPrintVolume({100, 100, 50});
        return state;
    }

    ObjectState placed(const geometry::Mesh& mesh, math::Vector3 offset)
    {
        ObjectState object(mesh, geometry::boundingBox(mesh).value());
        auto pose = object.transform().pose();
        pose.translation = offset;
        object.setPose(pose);
        return object;
    }

    Snapshot capture(const ObjectState& object, const SceneState& state,
                     const SupportCollection& supports = {}, double h = 1.0)
    {
        const SlicePart input[] = {{42, object, supports}};
        return captureSliceScene(input, state, h, 17);
    }

    template<class Reason>
    bool has(const Snapshot& data, Reason reason,
             std::optional<SliceOrigin> source = std::nullopt)
    {
        for (const auto& diagnostic : data->diagnostics)
        {
            const auto* found = std::get_if<Reason>(&diagnostic.reason);
            if (found && *found == reason && diagnostic.origin == source)
            {
                return true;
            }
        }
        return false;
    }

    bool rejectsIndex(const LayerPlan& plan, std::size_t index)
    {
        try
        {
            (void)plan.at(index);
            return false;
        }
        catch (const std::out_of_range&)
        {
            return true;
        }
    }

    void testPlan(tests::TestRunner& run)
    {
        using Numbers = std::numeric_limits<double>;
        const double tiny = Numbers::denorm_min();
        const double large = (Numbers::max)();

        run.run("Ten regular layers start at the bed", []
        {
            const LayerPlan grid(10, 1);
            const auto row = grid.at(9);
            return grid.status() == PlanStatus::Ready && grid.size() == 10 &&
                   grid.at(0).lower == 0 && grid.at(0).plane == 0.5 &&
                   row.index == 9 && row.upper == 10 && row.plane == 9.5;
        });
        run.run("Actual midpoint and thickness of the last partial layer", []
        {
            const LayerPlan grid(2.2, 1);
            const auto row = grid.at(2);
            return grid.size() == 3 && row.lower == 2 && row.upper == 2.2 &&
                   matchesScalar(row.thickness(), 0.2) && row.plane == 2.1;
        });
        run.run("A step taller than the part gives one partial layer", []
        {
            const LayerPlan grid(0.45, 1);
            return grid.size() == 1 && grid.at(0).plane == 0.225 &&
                   grid.at(0).thickness() == 0.45;
        });
        run.run("Decimal multiples have no phantom layer", []
        {
            return LayerPlan(0.07, 0.01).size() == 7 &&
                   LayerPlan(0.3, 0.1).size() == 3 &&
                   LayerPlan(10, 0.05).size() == 200;
        });
        run.run("One adjacent step is absorbed without changing the top", []
        {
            const double high = std::nextafter(1.0, 2.0);
            const double low = std::nextafter(1.0, 0.0);
            const LayerPlan grid(high, 0.25);
            return grid.size() == 4 && grid.at(3).upper == high &&
                   LayerPlan(low, 0.25).at(3).upper == low;
        });
        run.run("A two-step residual keeps its representable midpoint", []
        {
            const double mid = std::nextafter(1.0, 2.0);
            const double top = std::nextafter(mid, 2.0);
            const LayerPlan grid(top, 0.25);
            return grid.size() == 5 && grid.at(4).plane == mid;
        });
        run.run("Every interval is adjacent and sampled strictly inside", []
        {
            const LayerPlan grid(1000.001, 0.03);
            double previous = 0;
            for (std::size_t i = 0; i < grid.size(); ++i)
            {
                const auto row = grid.at(i);
                if (row.lower != previous || !(row.lower < row.plane &&
                                               row.plane < row.upper))
                {
                    return false;
                }
                previous = row.upper;
            }
            return previous == grid.top() && grid.size() == 33334;
        });
        run.run("Invalid heights have no layers", []
        {
            for (double h : {0.0, -1.0, Numbers::infinity(), Numbers::quiet_NaN()})
            {
                const LayerPlan grid(1, h);
                if (grid.status() != PlanStatus::InvalidHeight || grid.size() ||
                    !rejectsIndex(grid, 0)) return false;
            }
            return true;
        });
        run.run("Nonpositive and nonfinite tops are rejected", []
        {
            for (double z : {0.0, -1.0, Numbers::infinity(), Numbers::quiet_NaN()})
            {
                if (LayerPlan(z, 1).status() != PlanStatus::InvalidTop) return false;
            }
            return true;
        });
        run.run("Past-the-end access is rejected before index arithmetic", []
        {
            const LayerPlan grid(10, 1);
            return rejectsIndex(grid, 10) &&
                   rejectsIndex(grid, (std::numeric_limits<std::size_t>::max)());
        });
        run.run("Overflow is rejected before conversion to size_t", [=]
        {
            const auto limit = std::ldexp(1.0, std::numeric_limits<std::size_t>::digits);
            return LayerPlan(limit, 1).status() == PlanStatus::IndexOverflow &&
                   LayerPlan(large, tiny).status() == PlanStatus::IndexOverflow;
        });
        run.run("Insufficient precision is distinct from exhausted indices", [=]
        {
            if (LayerPlan(tiny, 1).status() != PlanStatus::InsufficientPrecision)
                return false;
            if constexpr (std::numeric_limits<std::size_t>::digits > 53)
            {
                return LayerPlan(0x1p53, 1).status() == PlanStatus::InsufficientPrecision;
            }
            return true;
        });
        run.run("Underflow of the quotient does not erase a real interval", [=]
        {
            const LayerPlan grid(1e-200, large);
            return grid.size() == 1 && grid.at(0).plane == 5e-201;
        });
        run.run("Midpoint near the largest double stays finite", [=]
        {
            const LayerPlan grid(large, large * 0.75);
            const auto last = grid.at(1);
            return grid.size() == 2 && last.lower < last.plane && last.plane < large;
        });
        run.run("A billion layers need no interval array", []
        {
            const LayerPlan grid(1e9, 1.0);
            return grid.size() == 1000000000 && grid.at(999999999).plane == 999999999.5;
        });
    }

    void testParts(tests::TestRunner& run)
    {
        const auto cube = geometry::makeCube(10);
        const auto object = placed(cube, {0, 0, 5});
        const auto state = limits();
        const SupportCollection empty;
        const SliceOrigin owner{42};

        run.run("One cube without supports produces a complete input", [&]
        {
            const auto data = capture(object, state);
            const auto& part = data->solids.at(0);
            return data->state() == SliceState::Ready && data->revision == 17 &&
                   data->volume->dimensions().z == 50 && data->plan.size() == 10 &&
                   data->solids.size() == 1 && part.origin == owner &&
                   part.mesh.get() != &cube && part.mesh->faceCount() == 12 &&
                   tests::matchesFace(*part.mesh, 0, {0, 2, 1}) &&
                   part.mesh->vertices()[0].z == 0 && cube.vertices()[0].z == -5;
        });
        run.run("Elevated geometry keeps all intervals below the part", [&]
        {
            const auto data = capture(placed(cube, {0, 0, 15}), state);
            return data->bounds->minimum.z == 10 && data->plan.size() == 20 &&
                   data->plan.at(9).plane == 9.5 && data->plan.at(10).plane == 10.5;
        });
        run.run("Rotation uses the original nonzero pivot exactly once", [&]
        {
            geometry::Mesh local;
            for (auto v : cube.vertices()) local.addVertex({v.x + 4, v.y, v.z + 5});
            for (const auto& f : cube.faces())
                local.addFace(f.indices[0], f.indices[1], f.indices[2]);
            auto moved = placed(local, {3, 0, 1});
            auto pose = moved.transform().pose();
            pose.rotation = math::Quaternion::fromAxisAngle(
                {0, 0, 1}, std::numbers::pi / 2
            );
            moved.setPose(pose);
            const auto data = capture(moved, state);
            return matchesVector(data->solids.at(0).mesh->vertices()[0], {12, -5, 1}) &&
                   matchesVector(local.vertices()[0], {-1, -5, 0});
        });
        run.run("Unused OBJ positions do not affect the plate or the stack", [&]
        {
            auto local = cube;
            local.addVertex({1e6, -1e6, 1e6});
            const auto data = capture(placed(local, {0, 0, 5}), state);
            return data->state() == SliceState::Ready && data->plan.size() == 10 &&
                   data->bounds->maximum.z == 10 && data->solids.at(0).mesh->vertexCount() == 9;
        });
        run.run("A capture survives changes and destruction of all borrowed inputs", []
        {
            const auto data = []
            {
                const auto mesh = geometry::makeCube(4);
                auto source = placed(mesh, {1, 2, 4});
                auto scene = limits();
                auto copy = capture(source, scene);
                source.reset();
                scene.clearPrintVolume();
                return copy;
            }();
            return data->volume && data->plan.size() == 6 &&
                   matchesVector(data->solids.at(0).mesh->vertices().at(0), {-1, 0, 2});
        });
        run.run("Distinct parts share a bed and global top", [&]
        {
            const auto other = placed(cube, {20, 0, 20});
            const SlicePart parts[] = {{42, object, empty}, {91, other, empty}};
            const auto data = captureSliceScene(parts, state, 0.5, 18);
            return data->state() == SliceState::Ready && data->revision == 18 &&
                   data->solids.at(1).origin == SliceOrigin{91} &&
                   data->bounds->maximum.x == 25 && data->plan.size() == 50;
        });
        run.run("Duplicate IDs fail before publishing ambiguous geometry", [&]
        {
            const SlicePart parts[] = {{42, object, empty}, {42, object, empty}};
            const auto data = captureSliceScene(parts, state, 1, 0);
            return data->state() == SliceState::Invalid && data->solids.empty() &&
                   has(data, SliceIssue::DuplicatePartId, owner);
        });
        run.run("Empty input has no global box or plan", [&]
        {
            const auto data = captureSliceScene({}, state, 1, 0);
            return data->state() == SliceState::Invalid && !data->bounds &&
                   has(data, SliceIssue::NoParts) && !data->plan.size();
        });
        run.run("A point cloud cannot create an interval", [&]
        {
            geometry::Mesh point;
            point.addVertex({0, 0, 100});
            const auto data = capture(placed(point, {}), state);
            return data->state() == SliceState::Invalid && has(data, SliceIssue::NoFaces, owner);
        });
        run.run("A missing plate permits inspection only", [&]
        {
            const auto data = capture(object, {});
            return data->state() == SliceState::InspectionOnly &&
                   has(data, SliceIssue::MissingVolume) && data->plan.size() == 10;
        });
        run.run("Bad h makes the entire plan invalid", [&]
        {
            const auto data = capture(object, state, empty, -1);
            return data->state() == SliceState::Invalid &&
                   data->plan.status() == PlanStatus::InvalidHeight;
        });
        run.run("Volume violations preserve the exact axes and owner", [&]
        {
            const auto data = capture(placed(cube, {49, 0, 4}), state);
            const auto& issue = data->diagnostics.at(0);
            const auto axes = std::get<VolumeCheck>(issue.reason);
            return data->state() == SliceState::InspectionOnly && issue.origin == owner &&
                   axes.outsideX && !axes.outsideY && axes.belowBed && !axes.aboveTop;
        });
        run.run("A surface at or below the bed cannot make a positive stack", [&]
        {
            const auto data = capture(placed(cube, {0, 0, -5}), state);
            return data->state() == SliceState::Invalid &&
                   data->plan.status() == PlanStatus::InvalidTop;
        });
    }

    void testGeometry(tests::TestRunner& run)
    {
        const SliceOrigin owner{42};
        const auto state = limits();
        geometry::Mesh triangle;
        triangle.addVertex({0, 0, 2});
        triangle.addVertex({1, 0, 2});
        triangle.addVertex({0, 1, 2});
        triangle.addFace(0, 1, 2);

        run.run("An open triangle has three boundary edges", [&]
        {
            const auto data = capture(placed(triangle, {}), state);
            return data->state() == SliceState::InspectionOnly &&
                   has(data, SliceIssue::OpenBoundary, owner) &&
                   data->diagnostics.at(0).count == 3;
        });
        run.run("Zero area with distinct indices and repeated indices are counted", [&]
        {
            auto mesh = triangle;
            mesh.addVertex({2, 0, 2});
            mesh.addFace(0, 1, 3);
            mesh.addFace(0, 0, 1);
            const auto data = capture(placed(mesh, {}), state);
            const auto& issue = data->diagnostics.at(0);
            return has(data, SliceIssue::DegenerateFace, owner) &&
                   issue.face == 1 && issue.count == 2;
        });
        run.run("Non-manifold shared edges prevent a ready input", [&]
        {
            auto mesh = triangle;
            mesh.addVertex({0, -1, 2});
            mesh.addVertex({0, 0, 3});
            mesh.addFace(1, 0, 3);
            mesh.addFace(0, 1, 4);
            const auto data = capture(placed(mesh, {}), state);
            return data->state() == SliceState::InspectionOnly &&
                   has(data, SliceIssue::NonManifoldEdge, owner);
        });
        run.run("Opposite copies of one triangle do not form a solid", [&]
        {
            auto mesh = triangle;
            mesh.addFace(2, 1, 0);
            const auto data = capture(placed(mesh, {}), state);
            return data->state() == SliceState::InspectionOnly &&
                   has(data, SliceIssue::DuplicateFace, owner) &&
                   data->diagnostics.at(0).face == 1 && data->diagnostics.at(0).count == 1;
        });
        run.run("Rotating a collinear triangle cannot make it valid", [&]
        {
            geometry::Mesh mesh;
            mesh.addVertex({0, 0, 0});
            mesh.addVertex({1, 1, 1});
            mesh.addVertex({3, 3, 3});
            auto index = mesh.addFace(0, 1, 2);
            auto part = placed(mesh, {5, 8, 10});
            auto pose = part.transform().pose();
            pose.rotation = math::Quaternion::fromEuler({0.5, 0.2, 0.7});
            part.setPose(pose);
            const auto data = capture(part, state);
            return has(data, SliceIssue::DegenerateFace, owner) &&
                   data->diagnostics.at(0).face == index;
        });
        run.run("Equal directions along a shared edge are diagnosed", [&]
        {
            auto mesh = triangle;
            mesh.addVertex({0, -1, 2});
            mesh.addFace(0, 1, 3);
            return has(capture(placed(mesh, {}), state),
                       SliceIssue::InconsistentWinding, owner);
        });
        run.run("Coincident positions are not silently welded", [&]
        {
            auto mesh = triangle;
            for (const auto& v : triangle.vertices()) mesh.addVertex(v);
            mesh.addFace(3, 5, 4);
            const auto data = capture(placed(mesh, {}), state);
            return has(data, SliceIssue::OpenBoundary, owner) &&
                   data->diagnostics.at(0).count == 6;
        });
        run.run("Unrepresentable cross products retain the face origin", [&]
        {
            geometry::Mesh mesh;
            mesh.addVertex({0, 0, 1});
            mesh.addVertex({1e200, 0, 1});
            mesh.addVertex({0, 1e200, 1});
            mesh.addFace(0, 1, 2);
            return has(capture(placed(mesh, {}), state), SliceIssue::NumericOverflow, owner);
        });
    }

    void testSupports(tests::TestRunner& run)
    {
        const auto mesh = geometry::makeCube(10);
        const auto object = placed(mesh, {0, 0, 15});
        const auto state = limits();
        const SupportProfile profile{2, 1, 0.5, 1, 2, 2, 1, 8};
        const auto pick = [&](double x)
        {
            return SupportAnchor::pick(
                object, {{x, 0, 0}, {0, 0, 1}, 30}
            ).value();
        };

        SupportCollection group;
        const auto id = group.insert(
            Support(pick(-3), ProjectedBase{}, profile), object, state
        ).value();
        const SliceOrigin source{42, id};

        run.run("An elevated cube uses the immutable support in world space", [&]
        {
            const auto body = group.items().at(id).evaluate(object, state);
            const auto data = capture(object, state, group);
            const auto& foot = data->solids.at(1);
            return data->state() == SliceState::Ready && foot.mesh == body.mesh &&
                   foot.origin == source && foot.bounds.minimum.z == 0 &&
                   foot.bounds.maximum.z == 10 && data->bounds->minimum.z == 0 &&
                   data->bounds->maximum.z == 20;
        });
        run.run("Selection and subsequent deletion cannot invalidate the capture", [&]
        {
            auto local = group;
            if (!local.select(id)) return false;
            const auto data = capture(object, state, local);
            return local.selected() == id && local.erase(id) &&
                   data->solids.at(1).mesh->faceCount() > 0 &&
                   data->solids.at(1).origin == source;
        });
        run.run("Stale anchors name the omitted support after replacement", [&]
        {
            auto old = group;
            old.modelReplaced();
            const auto replacement = placed(mesh, {0, 0, 15});
            const auto data = capture(replacement, state, old);
            return data->state() == SliceState::InspectionOnly &&
                   data->solids.size() == 1 && has(data, BaseStatus::StaleAnchor, source);
        });
        run.run("Clearing limits reports both the session and support failure", [&]
        {
            const auto data = capture(object, {}, group);
            return has(data, SliceIssue::MissingVolume) &&
                   has(data, BaseStatus::NoPlate, source) && data->solids.size() == 1;
        });
        run.run("Missing faces cannot hide stale support bindings", [&]
        {
            geometry::Mesh cloud;
            cloud.addVertex({0, 0, 1});
            const auto data = capture(placed(cloud, {}), state, group);
            return data->state() == SliceState::Invalid &&
                   has(data, SliceIssue::NoFaces, SliceOrigin{42}) &&
                   has(data, BaseStatus::StaleAnchor, source);
        });
        run.run("World support data survives destruction of the original cache", [&]
        {
            std::weak_ptr<const geometry::Mesh> ref;
            auto data = [&]
            {
                SupportCollection local;
                const auto key = local.insert(
                    Support(pick(2), ProjectedBase{}, profile), object, state
                ).value();
                ref = local.items().at(key).evaluate(object, state).mesh;
                return capture(object, state, local);
            }();
            if (ref.expired() || ref.lock() != data->solids.at(1).mesh) return false;
            data.reset();
            return ref.expired();
        });
        run.run("A shorter contact height can invalidate the stored profile", [&]
        {
            auto lowered = object;
            auto pose = object.transform().pose();
            pose.translation.z = 8;
            lowered.setPose(pose);
            const auto data = capture(lowered, state, group);
            return has(data, BodyStatus::InvalidProfile, source) &&
                   data->state() == SliceState::InspectionOnly && data->solids.size() == 1;
        });
        run.run("Ready bodies with colliding feet are both excluded", [&]
        {
            auto pair = group;
            const auto other = pair.insert(
                Support(pick(3), FixedBase{3, 0}, profile), object, state
            ).value();
            auto moved = object;
            auto pose = moved.transform().pose();
            pose.translation.x = 5;
            moved.setPose(pose);
            const auto data = capture(moved, state, pair);
            return pair.items().at(id).evaluate(moved, state).ready() &&
                   pair.items().at(other).evaluate(moved, state).ready() &&
                   has(data, Support::Approach::PeerHit, source) &&
                   has(data, Support::Approach::PeerHit, SliceOrigin{42, other}) &&
                   data->state() == SliceState::InspectionOnly && data->solids.size() == 1;
        });
        run.run("The high elbow of a descending spatial route sets the global top", [&]
        {
            const auto small = geometry::makeCube(6);
            const auto part = placed(small, {0, 0, 7});
            const auto anchor = SupportAnchor::pick(
                part, {{0, 0, 22}, {0, 0, -1}, 30}
            ).value();
            auto route = profile;
            route.spatial = true;
            route.bends = {{10, 0, 15}};
            SupportCollection saved;
            const auto support = saved.insert(
                Support(anchor, FixedBase{10, 0}, route), part, state
            );
            const auto data = capture(part, state, saved);
            return support && data->state() == SliceState::Ready &&
                   data->solids.at(0).bounds.maximum.z == 10 &&
                   data->bounds->maximum.z == 16 && data->plan.size() == 16;
        });
        run.run("Multi-part support validation is explicitly provisional", [&]
        {
            const auto other = placed(mesh, {20, 0, 5});
            const SupportCollection empty;
            const SlicePart parts[] = {{42, object, group}, {43, other, empty}};
            const auto data = captureSliceScene(parts, state, 1, 3);
            return data->solids.size() == 3 && data->state() == SliceState::InspectionOnly &&
                   has(data, SliceIssue::CrossPartSupportChecksPending, SliceOrigin{42});
        });
    }

    void testStackWork(tests::TestRunner& run)
    {
        const auto cube = geometry::makeCube(10);
        const auto object = placed(cube, {0, 0, 5});
        const auto scene = capture(object, limits());
        const auto preview = capture(object, SceneState{});

        run.run("Compact capture matches reference edge counts and duplicate IDs", [&]
        {
            std::mt19937 random(449);
            for (unsigned sample=0; sample<128; ++sample)
            {
                geometry::Mesh mesh;
                for (int i=0; i<18; ++i)
                    mesh.addVertex({double(i%5), double(i/5), double(i%3)});
                for (unsigned i=0; i<sample%60+2; ++i)
                {
                    const auto a=random()%18, b=random()%18, c=random()%18;
                    mesh.addFace(a,b,c);
                    if (i%7==0) mesh.addFace(c,b,a);
                }
                const auto data=capture(placed(mesh,{0,0,3}),limits());
                const auto topology=geometry::analyzeTopology(mesh);
                std::size_t duplicateCount=0;
                std::optional<std::size_t> witness;
                for (std::size_t i=0; i<mesh.faceCount(); ++i)
                {
                    const auto& edges=topology.faceEdges[i];
                    if (!edges) continue;
                    const auto& pair=topology.edges[edges->front()].incidences;
                    if (pair.size()!=2) continue;
                    const auto other=pair[0].faceIndex==i ?
                        pair[1].faceIndex : pair[0].faceIndex;
                    if (other<=i) continue;
                    const auto& a=mesh.faces()[i].indices;
                    const auto& b=mesh.faces()[other].indices;
                    if (std::is_permutation(a.begin(),a.end(),b.begin(),b.end()))
                    {
                        if (!duplicateCount) witness=other;
                        ++duplicateCount;
                    }
                }
                const auto matches=[&](SliceIssue issue, std::size_t count,
                                       std::optional<std::size_t> face={})
                {
                    for (const auto& d : data->diagnostics)
                    {
                        const auto* item=std::get_if<SliceIssue>(&d.reason);
                        if (item && *item==issue)
                            return count>0 && d.count==count && d.face==face;
                    }
                    return count==0;
                };
                if (!matches(SliceIssue::OpenBoundary,topology.boundaryEdgeCount) ||
                    !matches(SliceIssue::NonManifoldEdge,topology.nonManifoldEdgeCount) ||
                    !matches(SliceIssue::InconsistentWinding,topology.inconsistentWindingEdgeCount) ||
                    !matches(SliceIssue::DuplicateFace,duplicateCount,witness))
                    return false;
            }
            return true;
        });
        run.run("Cancellation interrupts capture, measurement and inspection", [&]
        {
            std::stop_source stopped;
            stopped.request_stop();
            const StackControl work{stopped.get_token()};
            const SupportCollection empty;
            const SlicePart parts[]={{1,object,empty}};
            const auto interrupted=[](auto task)
            {
                try { task(); }
                catch (const SliceCancelled&) { return true; }
                return false;
            };
            return interrupted([&]{ (void)captureSliceScene(parts,limits(),1,1,work); }) &&
                   interrupted([&]{ (void)measureStack(scene,StackMode::MetricsOnly,work); }) &&
                   interrupted([&]{ (void)inspectStack(preview,work); });
        });
        run.run("Progress counts finished layers without approving provisional geometry", [&]
        {
            std::atomic<std::size_t> count{};
            const StackControl work{{},&count};
            const auto measured=measureStack(scene,StackMode::WithDiagnostics,work);
            if (!std::holds_alternative<StackMetrics>(measured) || count!=10) return false;
            count=0;
            const auto report=inspectStack(preview,work);
            return count==10 && report.checked==10 && report.unresolved==0 &&
                   !report.first && std::holds_alternative<StackFailure>(measureStack(preview));
        });
        run.run("Undo and redo invalidate captured versions even for the same pose", [&]
        {
            PoseHistory history;
            auto pose=object.transform().pose();
            history.reset(pose);
            const auto version=history.revision();
            history.record(pose);
            if (history.revision()!=version) return false;
            pose.translation.x+=1;
            history.record(pose);
            const auto accept=[](const auto&){};
            return history.revision()==version+1 &&
                   history.restore(PoseHistory::Direction::Undo,accept) &&
                   history.revision()==version+2 &&
                   history.restore(PoseHistory::Direction::Redo,accept) &&
                   history.revision()==version+3;
        });
    }
}

int main()
{
    slicer::tests::TestRunner runner;
    testPlan(runner);
    testParts(runner);
    testGeometry(runner);
    testSupports(runner);
    testStackWork(runner);
    return runner.finish();
}