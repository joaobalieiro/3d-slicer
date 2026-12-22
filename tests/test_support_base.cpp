#include <cmath>
#include <limits>
#include <numbers>

#include "ImportTestSupport.hpp"
#include "scene/PoseHistory.hpp"
#include "scene/SupportBase.hpp"

int main()
{
    using namespace slicer;
    using namespace slicer::scene;
    using Limits = std::numeric_limits<double>;

    tests::TestRunner runner;

    // =========================================================
    // REFERENCE GEOMETRY
    // =========================================================

    geometry::Mesh mesh;

    mesh.addVertex({0, 0, 4});
    mesh.addVertex({8, 0, 4});
    mesh.addVertex({0, 8, 4});

    mesh.addFace(0, 1, 2);

    const auto box = geometry::boundingBox(mesh).value();

    const ObjectState object(mesh, box);

    const auto anchor = SupportAnchor::pick(
        object,
        {{1, 2, 10}, {0, 0, -1}, 20}
    ).value();

    SceneState scene;

    scene.applyPrintVolume({20, 16, 12});

    const SupportBase vertical{};

    const SupportBase fixed = FixedBase{1, 2};

    const auto place = [&](
        const ObjectState& part,
        const SupportBase& base,
        double radius = 1.0)
    {
        return evaluateSupportBase(
            anchor,
            part,
            base,
            radius,
            scene
        );
    };

    // Absolute tolerance in mm for this small analytical fixture.
    const auto at = [](
        math::Vector3 a,
        math::Vector3 b)
    {
        return math::norm(
            math::subtract(a, b)
        ) < 1e-12;
    };

    auto pose = object.transform().pose();

    pose.translation = {3, 4, 8};

    auto moved = object;

    moved.setPose(pose);

    // =========================================================
    // VERTICAL AND FIXED BASES
    // =========================================================

    runner.run("Default projection follows translation", [&]()
    {
        const auto r = place(moved, vertical);

        return r.ready() &&
               at(r.axis->base, {4, 6, 0}) &&
               at(r.axis->contact, {4, 6, 12}) &&
               std::abs(r.axis->length - 12.0) < 1e-12;
    });

    runner.run("Fixed XY produces a 5-12-13 triangle", [&]()
    {
        const auto r = place(moved, fixed);

        return r.ready() &&
               at(r.axis->base, {1, 2, 0}) &&
               at(r.axis->contact, {4, 6, 12}) &&
               std::abs(r.axis->length - 13.0) < 1e-12;
    });

    runner.run("Rotation about the pivot affects only the projected base", [&]()
    {
        auto part = object;

        auto p = part.transform().pose();

        p.rotation = math::Quaternion::fromAxisAngle(
            {0, 0, 1},
            std::numbers::pi / 2.0
        );

        part.setPose(p);

        const auto a = place(part, vertical);
        const auto b = place(part, fixed);

        return a.ready() &&
               b.ready() &&
               at(a.axis->base, {6, 1, 0}) &&
               at(b.axis->base, {1, 2, 0}) &&
               at(b.axis->contact, {6, 1, 4});
    });

    // =========================================================
    // POSE HISTORY
    // =========================================================

    runner.run("Undo, redo and reset resolve both policies", [&]()
    {
        PoseHistory history;

        history.reset(object.transform().pose());
        history.record(pose);

        auto part = moved;

        const SupportBase manual = FixedBase{-2, 3};

        const auto apply = [&](const auto& p)
        {
            part.setPose(p);
        };

        const auto check = [&](math::Vector3 expected)
        {
            const auto a = place(part, vertical);
            const auto b = place(part, manual);

            return a.ready() &&
                   b.ready() &&
                   at(a.axis->base, expected) &&
                   at(b.axis->base, {-2, 3, 0}) &&
                   at(a.axis->contact, b.axis->contact);
        };

        if (!history.restore(
                PoseHistory::Direction::Undo,
                apply
            ) ||
            !check({1, 2, 0}) ||
            !history.restore(
                PoseHistory::Direction::Redo,
                apply
            ) ||
            !check({4, 6, 0}))
        {
            return false;
        }

        part.reset();

        return check({1, 2, 0});
    });

    // =========================================================
    // COMPLETE FOOTPRINT
    // =========================================================

    runner.run("Circular foot may touch two edges", [&]()
    {
        return place(object, FixedBase{9, -7}).ready();
    });

    runner.run("Center inside but foot crosses X or Y", [&]()
    {
        return place(
                   object,
                   FixedBase{-9.5, 0}
               ).status == BaseStatus::FootOutsidePlate &&
               place(
                   object,
                   FixedBase{0, 7.5}
               ).status == BaseStatus::FootOutsidePlate;
    });

    runner.run("Tiny radius at the boundary still protrudes", [&]()
    {
        return place(
                   object,
                   FixedBase{10, 0},
                   (Limits::min)()
               ).status == BaseStatus::FootOutsidePlate;
    });

    // =========================================================
    // PRINT VOLUME CHANGES
    // =========================================================

    runner.run("Clearing and restoring limits preserves the manual base", [&]()
    {
        auto session = scene;

        session.clearPrintVolume();

        const auto a = evaluateSupportBase(
            anchor,
            moved,
            fixed,
            1,
            session
        );

        session.applyPrintVolume({20, 16, 12});

        const auto b = evaluateSupportBase(
            anchor,
            moved,
            fixed,
            1,
            session
        );

        return a.status == BaseStatus::NoPlate &&
               !a.ready() &&
               a.axis &&
               b.ready() &&
               at(a.axis->base, b.axis->base);
    });

    runner.run("Shrinking the plate invalidates an existing foot", [&]()
    {
        auto session = scene;

        const SupportBase manual = FixedBase{9, 0};

        session.applyPrintVolume({19, 16, 12});

        return place(object, manual).ready() &&
               evaluateSupportBase(
                   anchor,
                   object,
                   manual,
                   1,
                   session
               ).status == BaseStatus::FootOutsidePlate;
    });

    // =========================================================
    // INVALID CONTACTS
    // =========================================================

    runner.run("Zero length and horizontal supports are rejected", [&]()
    {
        auto part = object;

        auto p = object.transform().pose();

        p.translation.z = -4;

        part.setPose(p);

        const auto a = place(part, vertical);

        const auto b = place(
            part,
            FixedBase{0, 0}
        );

        return a.status == BaseStatus::ContactNotAboveBed &&
               a.axis &&
               a.axis->length == 0.0 &&
               b.status == BaseStatus::ContactNotAboveBed;
    });

    runner.run("Below bed, above ceiling and beyond X are rejected", [&]()
    {
        const auto status = [&](math::Vector3 translation)
        {
            auto part = object;

            auto p = object.transform().pose();

            p.translation = translation;

            part.setPose(p);

            return place(part, fixed).status;
        };

        return status({0, 0, -5}) ==
                   BaseStatus::ContactNotAboveBed &&
               status({0, 0, 9}) ==
                   BaseStatus::ContactOutsideVolume &&
               status({10, 0, 0}) ==
                   BaseStatus::ContactOutsideVolume;
    });

    runner.run("Another object cannot reuse the anchor", [&]()
    {
        const ObjectState other(mesh, box);

        const auto r = place(other, fixed);

        return r.status == BaseStatus::StaleAnchor &&
               !r.axis;
    });

    // =========================================================
    // INVALID PARAMETERS
    // =========================================================

    runner.run("Invalid radii are rejected", [&]()
    {
        for (double r : {
                 0.0,
                 -1.0,
                 Limits::infinity(),
                 Limits::quiet_NaN()
             })
        {
            if (place(object, fixed, r).status !=
                BaseStatus::InvalidRadius)
            {
                return false;
            }
        }

        return true;
    });

    runner.run("Non-finite XY cannot produce an axis", [&]()
    {
        const auto r = place(
            object,
            FixedBase{Limits::quiet_NaN(), 0}
        );

        return r.status == BaseStatus::InvalidXY &&
               !r.axis &&
               place(
                   object,
                   FixedBase{0, Limits::infinity()}
               ).status == BaseStatus::InvalidXY;
    });

    // =========================================================
    // NUMERICAL EXTREMES
    // =========================================================

    runner.run("Large representable length avoids squared overflow", [&]()
    {
        SceneState large;

        large.applyPrintVolume({
            4e200,
            4e200,
            12
        });

        const auto r = evaluateSupportBase(
            anchor,
            object,
            FixedBase{1e200, 0},
            1,
            large
        );

        return r.ready() &&
               std::abs(
                   r.axis->length / 1e200 - 1.0
               ) < 1e-12;
    });

    runner.run("Unrepresentable length is reported", [&]()
    {
        const double huge = (Limits::max)();

        const auto r = place(
            object,
            FixedBase{huge, huge}
        );

        return r.status == BaseStatus::NumericOverflow &&
               !r.axis;
    });

    return runner.finish();
}