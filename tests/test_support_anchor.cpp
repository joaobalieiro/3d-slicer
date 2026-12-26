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

    return runner.finish();
}