#include <cmath>
#include <numbers>

#include "ImportTestSupport.hpp"
#include "scene/PoseHistory.hpp"
#include "scene/SupportAnchor.hpp"

int main()
{
    using namespace slicer;
    using scene::ObjectState;
    using scene::PoseHistory;
    using scene::SupportAnchor;

    tests::TestRunner runner;

    geometry::Mesh mesh;

    const auto b = mesh.addVertex({6, 0, 0});
    const auto c = mesh.addVertex({0, 6, 0});
    const auto a = mesh.addVertex({0, 0, 0});

    mesh.addFace(a, b, c);

    const auto box = geometry::boundingBox(mesh).value();

    const ObjectState object(mesh, box);

    const geometry::PickRay ray{
        {1, 2, 10},
        {0, 0, -1},
        20
    };

    const auto anchor = SupportAnchor::pick(object, ray);

    const auto at = [](const auto& point, math::Vector3 expected)
    {
        return point &&
               math::norm(
                   math::subtract(*point, expected)
               ) < 1e-12;
    };

    // =========================================================
    // ORIGINAL CONTACT
    // =========================================================

    runner.run("Original face order and contact", [&]()
    {
        const auto& hit = anchor.value();
        const auto w = hit.weights();

        return hit.faceIndex() == 0 &&
               std::abs(w[0] - 0.5) < 1e-12 &&
               std::abs(w[1] - 1.0 / 6.0) < 1e-12 &&
               std::abs(w[2] - 1.0 / 3.0) < 1e-12 &&
               at(hit.worldPoint(object), {1, 2, 0});
    });

    runner.run("Vertex C avoids division by zero", [&]()
    {
        const auto vertex = SupportAnchor::pick(
            object,
            {{0, 6, 10}, {0, 0, -1}, 20}
        );

        return vertex &&
               at(vertex->worldPoint(object), {0, 6, 0});
    });

    runner.run("Miss inside the bounds", [&]()
    {
        return !SupportAnchor::pick(
            object,
            {{5, 5, 10}, {0, 0, -1}, 20}
        );
    });

    runner.run("Degenerate face cannot create an anchor", [&]()
    {
        geometry::Mesh line;

        const auto i = line.addVertex({0, 0, 0});
        const auto j = line.addVertex({2, 4, 0});

        line.addFace(i, j, j);

        const ObjectState flat(
            line,
            geometry::boundingBox(line).value()
        );

        return !SupportAnchor::pick(flat, ray);
    });

    // =========================================================
    // TRANSFORMED CONTACT
    // =========================================================

    // Local pivot (3, 3, 0).
    // The contact starts at (1, 2, 0).
    const scene::Transform::Pose pose{
        {4, -3, 7},
        math::Quaternion::fromAxisAngle(
            {1, 0, 0},
            std::numbers::pi / 2.0
        ),
        {0.25, 2, 3}
    };

    const math::Vector3 expected{6.5, 0, 5};

    runner.run("Pose preview preserves the original contact", [&]()
    {
        auto preview = object;

        preview.setPose(pose);

        return at(
                   anchor.value().worldPoint(preview),
                   expected
               ) &&
               at(
                   anchor.value().worldPoint(object),
                   {1, 2, 0}
               );
    });

    runner.run("Pick directly on a tilted object", [&]()
    {
        auto tilted = object;

        tilted.setPose(pose);

        const auto hit = SupportAnchor::pick(
            tilted,
            {{6.5, -10, 5}, {0, 1, 0}, 20}
        );

        return hit &&
               at(hit->worldPoint(object), {1, 2, 0});
    });

    runner.run("Reset restores the contact", [&]()
    {
        auto copy = object;

        copy.setPose(pose);
        copy.reset();

        return at(
            anchor.value().worldPoint(copy),
            {1, 2, 0}
        );
    });

    // =========================================================
    // POSE HISTORY
    // =========================================================

    runner.run("Undo and redo preserve the binding", [&]()
    {
        auto copy = object;

        PoseHistory history;

        history.reset(copy.transform().pose());

        copy.setPose(pose);
        history.record(pose);

        const auto apply = [&](const auto& value)
        {
            copy.setPose(value);
        };

        return history.restore(
                   PoseHistory::Direction::Undo,
                   apply
               ) &&
               at(
                   anchor.value().worldPoint(copy),
                   {1, 2, 0}
               ) &&
               history.restore(
                   PoseHistory::Direction::Redo,
                   apply
               ) &&
               at(
                   anchor.value().worldPoint(copy),
                   expected
               );
    });

    // =========================================================
    // OBJECT IDENTITY
    // =========================================================

    runner.run("Another instance of the same mesh is rejected", [&]()
    {
        const ObjectState other(mesh, box);

        return !anchor.value().worldPoint(other);
    });

    runner.run("Replacement with a matching face index is rejected", [&]()
    {
        geometry::Mesh replacement;

        replacement.addVertex({0, 0, 1});
        replacement.addVertex({1, 0, 1});
        replacement.addVertex({0, 1, 1});

        replacement.addFace(0, 1, 2);

        const ObjectState next(
            replacement,
            geometry::boundingBox(replacement).value()
        );

        return !anchor.value().worldPoint(next);
    });

    runner.run("Discarding an import candidate keeps the active anchor", [&]()
    {
        {
            const ObjectState candidate(mesh, box);

            if (anchor.value().worldPoint(candidate))
            {
                return false;
            }
        }

        return at(
            anchor.value().worldPoint(object),
            {1, 2, 0}
        );
    });

    // =========================================================
    // OBJECT AND MESH LIFETIME
    // =========================================================

    runner.run("An anchor can outlive its original mesh", [&]()
    {
        const auto stale = [&]()
        {
            const auto original = mesh;

            const ObjectState owner(original, box);

            return SupportAnchor::pick(owner, ray).value();
        }();

        return !stale.worldPoint(object);
    });

    runner.run("Cutaway back faces occlude but cannot anchor", [&]
    {
        auto layers = mesh;
        layers.addVertex({0, 0, 4});
        layers.addVertex({0, 6, 4});
        layers.addVertex({6, 0, 4});
        layers.addFace(3, 4, 5);

        const ObjectState owner(
            layers,
            geometry::boundingBox(layers).value()
        );

        const std::array<float, 4> cut{0, 0, 1, -5};

        const auto hit = geometry::pickFace(
            layers,
            math::identity(),
            ray,
            nullptr,
            cut
        );

        return hit &&
               !hit->frontFacing &&
               hit->faceIndex == 1 &&
               hit->distance == 6 &&
               std::abs(
                   hit->weights[1] - 1.0 / 3.0
               ) < 1e-12 &&
               !SupportAnchor::pick(owner, ray, cut) &&
               SupportAnchor::pick(
                   owner,
                   ray
               ).value().faceIndex() == 0 &&
               SupportAnchor::pick(
                   owner,
                   ray,
                   {0, 0, 1, -2}
               ).value().faceIndex() == 0;
    });

    runner.run("World normals use the inverse transpose and guard ownership", [&]
    {
        geometry::Mesh slope;
        slope.addVertex({0, 0, 0});
        slope.addVertex({6, 0, 6});
        slope.addVertex({0, 6, 0});
        slope.addFace(0, 1, 2);
        ObjectState part(slope, geometry::boundingBox(slope).value());
        const auto target = SupportAnchor::pick(part, ray).value();
        auto pose = part.transform().pose();
        pose.scale = {2, 1, 3};
        part.setPose(pose);
        return at(target.worldNormal(part), math::normalize({-3, 0, 2}).value()) &&
               !target.worldNormal(object);
    });

    geometry::Mesh tiles;
    for (int i = 0; i < 96; ++i)
    {
        const auto x = static_cast<double>((i * 37) % 32);
        const auto z = static_cast<double>(i / 32);
        const auto id = tiles.addVertex({x, 0, z});
        tiles.addVertex({x + 1, 0, z});
        tiles.addVertex({x, 1, z});
        if (i >= 64) tiles.addFace(id, id + 2, id + 1);
        else tiles.addFace(id, id + 1, id + 2);
    }
    ObjectState tiled(tiles, geometry::boundingBox(tiles).value());

    runner.run("BVH agrees with direct picking under cuts, rotations and scale", [&]
    {
        auto moved = tiled;
        auto pose = moved.transform().pose();
        pose.rotation = math::Quaternion::fromEuler({0.3, -0.4, 0.7});
        pose.translation = {5, 7, -3};
        pose.scale = {0.7, 2, 3};
        moved.setPose(pose);
        if (!tiled.faceTree() || moved.faceTree() != tiled.faceTree()) return false;
        const auto& model = moved.transform().modelMatrix();
        const auto& inv = moved.transform().inverseMatrix();
        const auto dir = math::normalize(
            math::transformDirection(model, {0, 0, -1})
        ).value();
        for (int i = -1; i <= 32; ++i)
        {
            const geometry::PickRay probe{
                math::transformPoint(model, {i + 0.25, 0.25, 5}), dir, 30
            };
            for (float z : {-3.f, -1.5f, -0.5f, 1.f})
            {
                const std::array<float, 4> cut{0, 0, 1, z};
                const auto direct = geometry::pickFace(tiles, inv, probe, nullptr, cut);
                const auto fast = geometry::pickFace(
                    tiles, inv, probe, nullptr, cut, moved.faceTree()
                );
                if (bool(direct) != bool(fast)) return false;
                if (fast && (direct->distance != fast->distance ||
                    direct->faceIndex != fast->faceIndex ||
                    direct->frontFacing != fast->frontFacing ||
                    direct->weights != fast->weights)) return false;
            }
        }
        return true;
    });

    runner.run("An unrelated BVH falls back to the original mesh", [&]
    {
        const auto hit = geometry::pickFace(
            mesh, math::identity(), ray, nullptr, {}, tiled.faceTree()
        );
        return hit && hit->faceIndex == 0 && hit->distance == 10;
    });

    runner.run("Equal-depth candidates keep original order across BVH leaves", [&]
    {
        geometry::Mesh overlap;
        for (int i = 0; i < 48; ++i)
        {
            const double x = i == 0 ? 100 : -100;
            const auto k = overlap.addVertex({-120 + x, -20, 0});
            overlap.addVertex({120 + x, -20, 0});
            overlap.addVertex({0, 20, 0});
            overlap.addFace(k, k + 1, k + 2);
        }
        const ObjectState part(overlap, geometry::boundingBox(overlap).value());
        return SupportAnchor::pick(part, ray).value().faceIndex() == 0;
    });

    runner.run("A narrow ray prunes unrelated leaves on a planar grid", [&]
    {
        std::size_t visited = 0;
        geometry::FaceTree::visit(tiles, tiled.faceTree(),
            [](const auto& bounds)
            {
                return bounds.minimum.x <= 0.25 && bounds.maximum.x >= 0.25;
            },
            [&](std::size_t) { ++visited; return false; });
        return visited >= 3 && visited < tiles.faceCount();
    });

    runner.run("Unused OBJ positions do not stretch the cut range", [&]
    {
        auto extra = mesh;
        extra.addVertex({1000000, 1000000, 1000000});
        ObjectState part(extra, geometry::boundingBox(extra).value());
        auto pose = part.transform().pose();
        pose.translation = {10, 20, 30};
        part.setPose(pose);
        const auto local = part.localSurfaceBounds();
        return local && local->maximum.x == 6 && local->maximum.z == 0 &&
               part.localBounds().maximum.x == 1000000 &&
               part.surfaceBounds().value().maximum.z == 30;
    });

    return runner.finish();
}