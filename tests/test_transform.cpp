#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <numbers>
#include <stdexcept>

#include "scene/Transform.hpp"
#include "scene/PoseEdit.hpp"
#include "scene/PoseHistory.hpp"

using slicer::math::Quaternion;
using slicer::math::Vector3;
using slicer::math::identity;
using slicer::math::transformPoint;
using slicer::scene::Transform;

namespace
{
    // Absolute tolerance in mm for the small coordinates below.
    bool matches(const Vector3& a, const Vector3& b)
    {
        return slicer::math::norm(
            slicer::math::subtract(a, b)
        ) <= 1e-12;
    }

    template<typename Exception>
    bool rejectsScale(Transform& object, double factor)
    {
        auto candidate = object.pose();
        candidate.scale.x = factor;

        try
        {
            object.setPose(candidate);
        }
        catch (const Exception&)
        {
            return true;
        }

        return false;
    }
}

/**
 * @brief Checks pivoted transforms and transactional pose updates.
 */
int main()
{
    int total = 0;
    int failures = 0;

    const auto record = [&](const char* name, bool passed)
    {
        ++total;
        failures += !passed;

        auto& output = passed ? std::cout : std::cerr;

        output << (passed ? "[PASS] " : "[FAIL] ")
               << name << '\n';
    };

    try
    {
        constexpr double HALF_PI = std::numbers::pi / 2.0;

        // Keep the field representation continuous at both Euler poles.
        // Verify the reconstructed orientation as well as the field values.
        {
            using Edit = slicer::scene::PoseEdit;
            constexpr double degree = std::numbers::pi / 180.0;

            for (const double sign : {-1.0, 1.0})
            {
                Vector3 reference{30 * degree, sign * 88 * degree, 0};
                bool continuous = true;
                for (const double pitch : {89.0, 90.0, 91.0, 120.0})
                {
                    const Vector3 input{30 * degree, sign * pitch * degree, 0};
                    const auto q = Quaternion::fromEuler(input);
                    const auto recovered = Edit::anglesForEditing(q, reference);
                    continuous = continuous && matches(input, recovered);
                    reference = recovered;
                }

                record(
                    sign > 0 ? "Continuous positive pitch" : "Continuous negative pitch",
                    continuous
                );

                Transform::Pose pose{};
                pose.rotation = Quaternion::fromEuler(reference);
                Edit edit;
                edit.rotationRadians.x = 35 * degree;
                const auto result = edit.applyTo(pose, reference);
                const auto expected = Quaternion::fromEuler(
                    {35 * degree, sign * 120 * degree, 0}
                );
                const Vector3 probe{1, 2, 3};
                record(
                    sign > 0 ? "Partial edit beyond +90" : "Partial edit beyond -90",
                    matches(
                        transformPoint(result.rotation.toMatrix(), probe),
                        transformPoint(expected.toMatrix(), probe)
                    )
                );
            }
        }

        // Round-trip noise must preserve redo without hiding small edits.
        {
            using History = slicer::scene::PoseHistory;
            using Direction = History::Direction;
            History history;
            Transform::Pose initial{};
            initial.rotation = Quaternion::fromEuler(
                {std::numbers::pi / 6, std::numbers::pi / 4, 0}
            );
            history.reset(initial);

            auto next = initial;
            next.translation.x = 4.0;
            history.record(next);

            Transform::Pose restored{};
            const auto capture = [&](const auto& pose) { restored = pose; };
            const bool undone = history.restore(Direction::Undo, capture);
            slicer::scene::PoseEdit edit;
            edit.rotationRadians.y = std::numbers::pi / 4;
            history.record(edit.applyTo(restored));
            record(
                "Retyping Y = 45 degrees preserves redo",
                undone && history.restore(Direction::Redo, capture) &&
                restored.translation.x == 4.0
            );

            history.reset({});
            Transform::Pose noise{};
            noise.rotation = Quaternion::fromAxisAngle(
                {0, 0, 1}, std::numeric_limits<double>::epsilon()
            );
            history.record(noise);
            record(
                "Matrix roundoff does not create an undo step",
                !history.restore(Direction::Undo, capture)
            );

            auto small = noise;
            small.rotation = Quaternion::fromAxisAngle({0, 0, 1}, 1.0e-12);
            history.record(small);
            record(
                "Small intentional rotations remain reversible",
                history.restore(Direction::Undo, capture)
            );

            small = {};
            small.translation.y = 1.0e-16;
            history.record(small);
            record(
                "Linear edits remain exact",
                history.restore(Direction::Undo, capture)
            );
        }

        const Vector3 pivot{2, 3, 4};
        const Vector3 point{3, 4, 5};

        Transform object(pivot);

        record(
            "Initial pose preserves local coordinates",
            object.modelMatrix().elements() == identity().elements() &&
            object.inverseMatrix().elements() == identity().elements()
        );

        const auto z = Quaternion::fromAxisAngle(
            {0, 0, 1},
            HALF_PI
        );

        const auto x = Quaternion::fromAxisAngle(
            {1, 0, 0},
            HALF_PI
        );

        object.setPose({
            {5, -2, 1},
            z,
            {2, 3, 4}
        });

        const auto world = [&](const Vector3& p)
        {
            return transformPoint(object.modelMatrix(), p);
        };

        record(
            "Local scale, pivoted rotation and world translation",
            matches(world(pivot), {7, 1, 5}) &&
            matches(world(point), {4, 3, 9}) &&
            matches(
                transformPoint(object.inverseMatrix(), {4, 3, 9}),
                point
            )
        );

        object.rotateWorld(x);

        record(
            "World rotation keeps the translated pivot fixed",
            matches(world(pivot), {7, 1, 5}) &&
            matches(world(point), {4, -3, 7})
        );

        object.rotateWorld(x.inverse());
        object.translateWorld({1, 2, 3});

        const bool moved = matches(world(point), {5, 5, 12});

        object.translateWorld({-1, -2, -3});

        record(
            "Inverse increments restore the previous pose",
            moved && matches(world(point), {4, 3, 9})
        );

        const auto model = object.modelMatrix();
        const auto inverse = object.inverseMatrix();

        const double tiny =
            std::numeric_limits<double>::denorm_min();

        record(
            "Rejected scale preserves pose and both matrices",
            rejectsScale<std::invalid_argument>(object, 0.0) &&
            rejectsScale<std::invalid_argument>(object, -1.0) &&
            rejectsScale<std::overflow_error>(object, tiny) &&
            object.pose().scale.x == 2.0 &&
            object.modelMatrix().elements() == model.elements() &&
            object.inverseMatrix().elements() == inverse.elements()
        );

        // =====================================================
        // PARTIAL NUMERICAL POSE EDITING
        // =====================================================

        {
            const auto original = object.pose();

            slicer::scene::PoseEdit edit;

            edit.translationMm.x = 0.0;

            const auto edited = edit.applyTo(original);

            record(
                "Partial translation preserves rotation and scale",
                edited.translation.x == 0.0 &&
                edited.translation.y == original.translation.y &&
                edited.translation.z == original.translation.z &&
                edited.rotation.toMatrix().elements() ==
                    original.rotation.toMatrix().elements() &&
                edited.scale.x == original.scale.x &&
                edited.scale.y == original.scale.y &&
                edited.scale.z == original.scale.z
            );

            edit.rotationRadians.z =
                std::numeric_limits<double>::infinity();

            bool invalidRejected = false;

            try
            {
                (void)edit.applyTo(original);
            }
            catch (const std::invalid_argument&)
            {
                invalidRejected = true;
            }

            record(
                "Invalid numerical edit preserves committed state",
                invalidRejected &&
                object.modelMatrix().elements() ==
                    model.elements() &&
                object.inverseMatrix().elements() ==
                    inverse.elements()
            );
        }

        // =====================================================
        // TRANSFORMATION HISTORY
        // =====================================================

        {
            using History =
                slicer::scene::PoseHistory;

            using Direction =
                History::Direction;

            History history;

            Transform::Pose pose{};

            const auto apply =
                [&](const auto& p)
            {
                pose = p;
            };

            history.reset(pose);

            // =================================================
            // BOUNDED CIRCULAR STORAGE
            // =================================================

            // Exceed the configured history capacity.
            for (int i = 1; i <= 105; ++i)
            {
                pose.translation.x = i;

                history.record(pose);
            }

            int count = 0;

            while (
                history.restore(
                    Direction::Undo,
                    apply
                )
            )
            {
                ++count;
            }

            record(
                "History retains 100 edits",
                count == 100 &&
                pose.translation.x == 5
            );

            // =================================================
            // IDENTICAL TRANSFORMATIONS
            // =================================================

            // =================================================
            // INTERACTION PREVIEW ISOLATION
            // =================================================

            // A temporary graphical transformation must not
            // alter the committed history state before the
            // interaction is explicitly completed.
            const auto snapshot =
                history.current();

            auto preview = snapshot;

            preview.translation.x += 20.0;

            record(
                "Preview cannot modify committed history",
                preview.translation.x == 25.0 &&
                history.current().translation.x == 5.0
            );

            // Recommitting an unchanged snapshot must preserve
            // the existing redo branch.
            history.record(snapshot);

            record(
                "No-op preserves redo",
                history.restore(
                    Direction::Redo,
                    apply
                ) &&
                pose.translation.x == 6
            );

            // =================================================
            // REDO BRANCH INVALIDATION
            // =================================================

            pose.translation.y = 12;

            history.record(pose);

            record(
                "A new edit discards redo",
                !history.restore(
                    Direction::Redo,
                    apply
                )
            );

            // =================================================
            // TRANSACTIONAL RESTORATION FAILURE
            // =================================================

            bool rejected = false;

            try
            {
                history.restore(
                    Direction::Undo,
                    [](const auto&)
                    {
                        throw std::runtime_error(
                            "Rejected pose"
                        );
                    }
                );
            }
            catch (const std::runtime_error&)
            {
                rejected = true;
            }

            record(
                "Rejected restore preserves cursor",
                rejected &&
                history.restore(
                    Direction::Undo,
                    apply
                ) &&
                pose.translation.x == 6 &&
                pose.translation.y == 0
            );

            // =================================================
            // MODEL REPLACEMENT
            // =================================================

            history.reset(Transform::Pose{});

            record(
                "Model replacement clears both directions",
                !history.restore(
                    Direction::Undo,
                    apply
                ) &&
                !history.restore(
                    Direction::Redo,
                    apply
                )
            );
        }

        object.reset();

        record(
            "Reset restores identity and retains the pivot",
            matches(object.pivot(), pivot) &&
            object.modelMatrix().elements() == identity().elements() &&
            object.inverseMatrix().elements() == identity().elements()
        );
    }
    catch (const std::exception& error)
    {
        std::cerr << "[FAIL] Unexpected exception: "
                  << error.what() << '\n';

        return EXIT_FAILURE;
    }

    std::cout << "\nTotal tests: " << total << '\n';
    std::cout << "Passed: " << total - failures << '\n';
    std::cout << "Failed: " << failures << '\n';

    return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}