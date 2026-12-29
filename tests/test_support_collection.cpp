#include <cmath>
#include <limits>

#include "ImportTestSupport.hpp"
#include "scene/SupportCollection.hpp"
#include "slicing/SliceScene.hpp"
#include "scene/PoseHistory.hpp"
#include "geometry/MeshTopology.hpp"

int main()
{
    using namespace slicer;
    using namespace slicer::scene;

    tests::TestRunner runner;

    // =========================================================
    // REFERENCE GEOMETRY
    // =========================================================

    geometry::Mesh part;

    part.addVertex({0, 0, 12});
    part.addVertex({16, 0, 12});
    part.addVertex({0, 16, 12});

    part.addFace(0, 2, 1);

    const auto box = geometry::boundingBox(part).value();

    const ObjectState object(part, box);

    SceneState scene;

    scene.applyPrintVolume({32, 32, 20});

    const auto pick = [&](double x, double y)
    {
        return SupportAnchor::pick(
            object,
            {{x, y, 0}, {0, 0, 1}, 30}
        ).value();
    };

    const SupportProfile p{
        2, 1, 0.5,
        1, 2, 2, 1,
        8
    };

    const Support first(
        pick(4, 6),
        ProjectedBase{},
        p
    );

    const Support second(
        pick(10, 2),
        FixedBase{10, 2},
        p
    );

    SupportCollection initial;

    const auto a = initial.insert(
        first,
        object,
        scene
    ).value();

    const auto b = initial.insert(
        second,
        object,
        scene
    ).value();

    // =========================================================
    // INDEPENDENT IDENTIFIERS AND GEOMETRY
    // =========================================================

    runner.run("Independent IDs and meshes", [&]()
    {
        const auto left =
            initial.items().at(a).evaluate(object, scene);

        const auto right =
            initial.items().at(b).evaluate(object, scene);

        return a != b &&
               initial.items().size() == 2 &&
               !initial.selected() &&
               left.ready() &&
               right.ready() &&
               left.mesh != right.mesh;
    });

    // =========================================================
    // SELECTION AND CACHE REUSE
    // =========================================================

    runner.run("Selection does not rebuild geometry", [&]()
    {
        auto group = initial;

        const auto& item = group.items().at(a);

        const auto before = item.evaluate(object, scene);

        return group.select(a) &&
               !group.select(0) &&
               group.selected() == a &&
               group.select(b) &&
               group.select(std::nullopt) &&
               !group.selected() &&
               item.evaluate(object, scene).mesh ==
                   before.mesh;
    });

    // =========================================================
    // INSERTION
    // =========================================================

    runner.run("Rejected draft leaves IDs and selection untouched", [&]()
    {
        auto group = initial;

        group.select(a);

        const Support bad(
            pick(2, 2),
            FixedBase{16, 0},
            p
        );

        const Support good(
            pick(2, 2),
            ProjectedBase{},
            p
        );

        return !group.insert(bad, object, scene) &&
               group.selected() == a &&
               group.items().size() == 2 &&
               group.insert(
                   good,
                   object,
                   scene
               ).value() == b + 1;
    });

    // =========================================================
    // PARAMETER EDITING
    // =========================================================

    runner.run("Edit changes one mesh and preserves the binding", [&]()
    {
        auto group = initial;

        group.select(a);

        const auto before =
            group.items().at(a).evaluate(object, scene);

        const auto other =
            group.items().at(b).evaluate(object, scene);

        auto changed = p;

        changed.segments = 16;

        if (!group.edit(
                a,
                FixedBase{-2, 0},
                changed,
                object,
                scene
            ))
        {
            return false;
        }

        const auto& item = group.items().at(a);

        const auto after = item.evaluate(object, scene);

        return after.ready() &&
               after.mesh != before.mesh &&
               after.mesh->faceCount() == 192 &&
               group.selected() == a &&
               after.placement.axis->base.x == -2 &&
               item.anchor().weights() ==
                   first.anchor().weights() &&
               group.items().at(b).evaluate(
                   object,
                   scene
               ).mesh == other.mesh;
    });

    runner.run("Failed edit preserves the last valid definition", [&]()
    {
        auto group = initial;

        const auto before =
            group.items().at(a).evaluate(object, scene);

        auto invalid = p;

        invalid.tipRadius = p.shaftRadius;

        return !group.edit(
                   a,
                   FixedBase{0, 0},
                   invalid,
                   object,
                   scene
               ) &&
               !group.edit(
                   0,
                   ProjectedBase{},
                   p,
                   object,
                   scene
               ) &&
               group.items().at(a).profile().tipRadius ==
                   p.tipRadius &&
               group.items().at(a).evaluate(
                   object,
                   scene
               ).mesh == before.mesh;
    });

    // =========================================================
    // REMOVAL AND IDENTIFIER STABILITY
    // =========================================================

    runner.run("Removal does not renumber or recycle IDs", [&]()
    {
        auto group = initial;

        group.select(b);

        return group.erase(a) &&
               group.selected() == b &&
               !group.erase(a) &&
               group.erase(b) &&
               !group.selected() &&
               group.items().empty() &&
               group.insert(
                   first,
                   object,
                   scene
               ).value() > b;
    });

    // =========================================================
    // OBJECT TRANSFORMATIONS
    // =========================================================

    runner.run("Moving the owner updates only projected XY", [&]()
    {
        auto moved = object;

        auto pose = moved.transform().pose();

        pose.translation = {1, 2, 3};

        moved.setPose(pose);

        auto group = initial;

        const auto& item = group.items().at(a);

        const auto original = item.evaluate(object, scene);

        const auto left = item.evaluate(moved, scene);

        const auto right =
            group.items().at(b).evaluate(moved, scene);

        return left.ready() &&
               right.ready() &&
               left.mesh != original.mesh &&
               std::abs(
                   left.placement.axis->base.x - 5
               ) < 1e-12 &&
               right.placement.axis->base.x == 10 &&
               std::abs(
                   right.placement.axis->contact.z - 15
               ) < 1e-12;
    });

    runner.run("Shortened support recovers after reset", [&]()
    {
        auto moved = object;

        auto pose = moved.transform().pose();

        pose.translation.z = -8;

        moved.setPose(pose);

        const auto& item = initial.items().at(a);

        const auto invalid = item.evaluate(moved, scene);

        moved.reset();

        return invalid.status == BodyStatus::InvalidProfile &&
               !invalid.mesh &&
               item.evaluate(moved, scene).ready();
    });

    // =========================================================
    // PRINT VOLUME CHANGES
    // =========================================================

    runner.run("Clearing limits does not remove definitions", [&]()
    {
        auto session = scene;

        session.clearPrintVolume();

        auto group = initial;

        const auto& item = group.items().at(a);

        const auto result = item.evaluate(object, session);

        return result.placement.status ==
                   BaseStatus::NoPlate &&
               !result.mesh &&
               !group.insert(first, object, session) &&
               group.items().size() == 2 &&
               item.evaluate(object, scene).ready();
    });

    runner.run("A smaller plate can invalidate just one support", [&]()
    {
        auto session = scene;

        // X = 10.75 admits the tip at 10.5
        // but clips the foot at 12.
        session.applyPrintVolume({21.5, 32, 20});

        auto group = initial;

        const auto& item = group.items().at(b);

        return group.items().at(a).evaluate(
                   object,
                   session
               ).ready() &&
               item.evaluate(
                   object,
                   session
               ).placement.status ==
                   BaseStatus::FootOutsidePlate &&
               group.edit(
                   b,
                   FixedBase{7, 2},
                   p,
                   object,
                   session
               ) &&
               item.evaluate(object, session).ready();
    });

    runner.run("Moving only the base cannot repair a protruding tip", [&]()
    {
        auto session = scene;

        session.applyPrintVolume({20, 32, 20});

        auto group = initial;

        const Support draft(
            second.anchor(),
            FixedBase{4, 2},
            p
        );

        return draft.evaluate(
                   object,
                   session
               ).status == BodyStatus::OutsideVolume &&
               !group.edit(
                   b,
                   draft.base(),
                   p,
                   object,
                   session
               ) &&
               std::get<FixedBase>(
                   group.items().at(b).base()
               ).x == 10;
    });

    // =========================================================
    // CACHED GEOMETRY REVALIDATION
    // =========================================================

    runner.run("Cached intermediate rings are checked against new limits", [&]()
    {
        auto moved = object;

        auto pose = moved.transform().pose();

        pose.translation.x = 11;

        moved.setPose(pose);

        SceneState wide;

        wide.applyPrintVolume({36, 32, 20});

        auto profile = p;

        profile.footRadius = 3;

        const Support item(
            first.anchor(),
            FixedBase{13, 0},
            profile
        );

        const auto valid = item.evaluate(moved, wide);

        const auto invalid = item.evaluate(moved, scene);

        return valid.ready() &&
               invalid.status == BodyStatus::OutsideVolume &&
               !invalid.mesh &&
               item.evaluate(
                   moved,
                   wide
               ).mesh == valid.mesh;
    });

    // =========================================================
    // MODEL IMPORT AND REPLACEMENT
    // =========================================================

    runner.run("Discarding an import candidate preserves the active selection", [&]()
    {
        auto group = initial;

        group.select(a);

        const auto& item = group.items().at(a);

        const auto original = item.evaluate(object, scene);

        {
            const ObjectState candidate(part, box);

            if (item.evaluate(candidate, scene).ready())
            {
                return false;
            }
        }

        return group.selected() == a &&
               item.evaluate(
                   object,
                   scene
               ).mesh == original.mesh;
    });

    runner.run("Replacement invalidates old bindings without deleting them", [&]()
    {
        auto group = initial;

        group.select(a);

        const ObjectState replacement(part, box);

        group.modelReplaced();

        const auto stale = group.items().at(a).evaluate(
            replacement,
            scene
        );

        return !group.selected() &&
               group.items().size() == 2 &&
               stale.placement.status ==
                   BaseStatus::StaleAnchor &&
               !stale.mesh &&
               !group.edit(
                   a,
                   ProjectedBase{},
                   p,
                   replacement,
                   scene
               ) &&
               group.erase(a);
    });

    // =========================================================
    // CAPACITY VALIDATION
    // =========================================================

    runner.run("An oversized profile cannot be committed", [&]()
    {
        auto profile = p;

        profile.segments =
            (std::numeric_limits<std::size_t>::max)();

        const Support draft(
            first.anchor(),
            ProjectedBase{},
            profile
        );

        auto group = initial;

        return draft.evaluate(
                   object,
                   scene
               ).status == BodyStatus::CapacityExceeded &&
               !group.insert(draft, object, scene) &&
               group.items().size() == 2;
    });

    // A downward contact at Z = 12 and
    // an optional obstruction at Z = 6.
    using Approach = Support::Approach;

    const auto checkPath = [&](int obstruction)
    {
        geometry::Mesh model;

        const auto add = [&](double z, bool up)
        {
            const auto i = model.addVertex({0, 0, z});
            const auto j = model.addVertex({16, 0, z});
            const auto k = model.addVertex({0, 16, z});

            model.addFace(
                i,
                up ? j : k,
                up ? k : j
            );
        };

        add(12, false);

        if (obstruction != 0)
        {
            add(6, obstruction > 0);
        }

        const ObjectState owner(
            model,
            geometry::boundingBox(model).value()
        );

        const auto target = SupportAnchor::pick(
            owner,
            {{4, 4, 9}, {0, 0, 1}, 10}
        ).value();

        return Support(
            target,
            ProjectedBase{},
            p
        ).approach(owner, scene);
    };

    runner.run(
        "Bottom contact excludes its own endpoint",
        [&]()
        {
            return checkPath(0) == Approach::Clear;
        }
    );

    runner.run(
        "Either winding can obstruct the centerline",
        [&]()
        {
            return checkPath(1) == Approach::Blocked &&
                   checkPath(-1) == Approach::Blocked;
        }
    );

    runner.run(
        "Reject an approach through the back of the contact",
        [&]()
        {
            auto inverted = object;

            auto pose = inverted.transform().pose();

            pose.rotation = math::Quaternion(0, 1, 0, 0);

            inverted.setPose(pose);

            return first.approach(inverted, scene) ==
                       Approach::WrongSide &&
                   !SupportCollection{}.insert(
                       first,
                       inverted,
                       scene
                   );
        }
    );

    runner.run(
        "A side face needs an outward base offset",
        [&]()
        {
            geometry::Mesh wall;

            wall.addVertex({0, 0, 0});
            wall.addVertex({0, 12, 0});
            wall.addVertex({0, 0, 18});

            wall.addFace(0, 1, 2);

            const ObjectState owner(
                wall,
                geometry::boundingBox(wall).value()
            );

            const auto target = SupportAnchor::pick(
                owner,
                {{5, 2, 10}, {-1, 0, 0}, 10}
            ).value();

            const Support vertical(
                target,
                ProjectedBase{},
                p
            );

            const Support outside(
                target,
                FixedBase{5, 2},
                p
            );

            const Support inside(
                target,
                FixedBase{-5, 2},
                p
            );

            SupportCollection group;

            const auto route = group.suggest(
                vertical,
                owner,
                scene
            );

            return route &&
                   route->profile().bends.size() == 1 &&
                   route->profile().bends.front().x > 0 &&
                   group.insert(*route, owner, scene) &&
                   vertical.approach(owner, scene) ==
                       Approach::WrongSide &&
                   inside.approach(owner, scene) ==
                       Approach::WrongSide &&
                   outside.approach(owner, scene) ==
                       Approach::Clear;
        }
    );

    runner.run(
        "Stale anchors and missing limits cannot be confirmed",
        [&]()
        {
            const ObjectState other(part, box);

            return first.approach(other, scene) ==
                       Approach::Invalid &&
                   first.approach(object, SceneState{}) ==
                       Approach::Invalid;
        }
    );

    // =========================================================
    // VOLUMETRIC MODEL COLLISIONS
    // =========================================================

    // A small triangle offset from the vertical axis at (4, 4).
    const auto probe = [&](double x, double y, double z)
    {
        auto mesh = part;

        const auto i = mesh.addVertex({
            4 + x,
            4 + y,
            z
        });

        const auto j = mesh.addVertex({
            4 + x + 0.04,
            4 + y,
            z
        });

        const auto k = mesh.addVertex({
            4 + x,
            4 + y + 0.04,
            z
        });

        mesh.addFace(i, j, k);

        const ObjectState owner(
            mesh,
            geometry::boundingBox(mesh).value()
        );

        const auto target = SupportAnchor::pick(
            owner,
            {{4, 4, 0}, {0, 0, 1}, 20}
        ).value();

        const Support draft(
            target,
            ProjectedBase{},
            p
        );

        // Every obstacle in this test must leave
        // the centerline unobstructed.
        return draft.approach(owner, scene) == Approach::Clear
            ? draft.clearance(owner, scene)
            : Approach::Invalid;
    };

    runner.run(
        "Foot and lower taper block off-axis faces",
        [&]
        {
            return probe(1.8, 0, 0.5) == Approach::ModelHit &&
                   probe(1.3, 0, 2) == Approach::ModelHit;
        }
    );

    runner.run(
        "Shaft detects containment and lateral tangency",
        [&]
        {
            return probe(0.8, 0, 6) == Approach::ModelHit &&
                   probe(1, 0, 6) == Approach::ModelHit;
        }
    );

    runner.run(
        "Upper taper and tip reject unintended contact",
        [&]
        {
            return probe(0.65, 0, 10) == Approach::ModelHit &&
                   probe(0.2, 0, 11.85) == Approach::ModelHit;
        }
    );

    runner.run(
        "A bounding box alone cannot reject a support",
        [&]
        {
            return probe(0.85, 0.85, 6) == Approach::Clear &&
                   probe(1.1, 0, 6) == Approach::Clear;
        }
    );

    // =========================================================
    // SUPPORT-TO-SUPPORT COLLISIONS
    // =========================================================

    runner.run(
        "Overlapping feet reject a new ID and preserve selection",
        [&]
        {
            auto group = initial;

            group.select(a);

            const Support nearby(
                pick(5, 6),
                ProjectedBase{},
                p
            );

            return group.check(
                       nearby,
                       object,
                       scene
                   ) == Approach::PeerHit &&
                   !group.insert(nearby, object, scene) &&
                   group.selected() == a &&
                   group.items().size() == 2;
        }
    );

    runner.run(
        "Crossed shafts reject an edit even with separate feet",
        [&]
        {
            auto group = initial;

            const Support crossing(
                first.anchor(),
                FixedBase{14, -1},
                p
            );

            return group.check(
                       crossing,
                       object,
                       scene,
                       a
                   ) == Approach::PeerHit &&
                   !group.edit(
                       a,
                       crossing.base(),
                       p,
                       object,
                       scene
                   ) &&
                   std::holds_alternative<ProjectedBase>(
                       group.items().at(a).base()
                   );
        }
    );

    runner.run(
        "Both conflicts recover after movement or removal",
        [&]
        {
            auto group = initial;

            auto moved = object;

            auto pose = moved.transform().pose();

            pose.translation = {5, -3, 0};

            moved.setPose(pose);

            return group.status(a, moved, scene) ==
                       Approach::PeerHit &&
                   group.status(b, moved, scene) ==
                       Approach::PeerHit &&
                   group.status(a, object, scene) ==
                       Approach::Clear &&
                   group.status(a, moved, scene) ==
                       Approach::PeerHit &&
                   group.erase(b) &&
                   group.status(a, moved, scene) ==
                       Approach::Clear;
        }
    );

    runner.run(
        "Inclined anchor permits local tip contact",
        [&]
        {
            auto tilted = object;

            auto pose = tilted.transform().pose();

            pose.rotation = math::Quaternion::fromAxisAngle(
                {1, 0, 0},
                0.4
            );

            tilted.setPose(pose);

            return first.clearance(tilted, scene) ==
                   Approach::Clear;
        }
    );

    runner.run(
        "Overlapping support boxes can still be clear",
        [&]
        {
            SupportCollection group;

            const Support diagonal(
                pick(7, 3),
                ProjectedBase{},
                p
            );

            return group.insert(first, object, scene) &&
                   group.insert(diagonal, object, scene);
        }
    );

    runner.run(
        "Cached checks follow volume changes and edits",
        [&]
        {
            auto group = initial;

            auto small = scene;

            small.applyPrintVolume({21, 32, 20});

            return group.status(b, object, scene) ==
                       Approach::Clear &&
                   group.status(b, object, small) ==
                       Approach::Invalid &&
                   group.edit(
                       b,
                       FixedBase{7, 2},
                       p,
                       object,
                       small
                   ) &&
                   group.status(b, object, small) ==
                       Approach::Clear;
        }
    );

    // =========================================================
    // ARTICULATED ROUTES AND OBSTACLE AVOIDANCE
    // =========================================================

    runner.run(
        "Route clears an obstacle piercing the original chord",
        [&]
        {
            auto mesh = part;

            const auto i = mesh.addVertex({3, 5, 6});
            const auto j = mesh.addVertex({5, 5, 6});
            const auto k = mesh.addVertex({4, 7, 6});

            mesh.addFace(i, j, k);

            const ObjectState owner(
                mesh,
                geometry::boundingBox(mesh).value()
            );

            const auto target = SupportAnchor::pick(
                owner,
                {{4, 6, 8}, {0, 0, 1}, 20}
            ).value();

            SupportCollection group;

            const Support straight(
                target,
                FixedBase{4, 6},
                p
            );

            auto bent = p;

            bent.bends = {
                {8, 6, 5},
                {8, 6, 7}
            };

            const Support routed(
                target,
                straight.base(),
                bent
            );

            const auto suggested = group.suggest(
                straight,
                owner,
                scene
            );

            return straight.approach(owner, scene) ==
                       Approach::Blocked &&
                   group.check(routed, owner, scene) ==
                       Approach::Clear &&
                   suggested &&
                   std::get<FixedBase>(
                       suggested->base()
                   ).x == 4 &&
                   group.items().empty() &&
                   group.insert(routed, owner, scene);
        }
    );

    runner.run(
        "A bent shaft still collides with a neighboring support",
        [&]
        {
            auto group = initial;

            auto bent = p;

            bent.bends = {
                {10, 2, 6}
            };

            const Support draft(
                first.anchor(),
                first.base(),
                bent
            );

            return group.check(
                       draft,
                       object,
                       scene,
                       a
                   ) == Approach::PeerHit &&
                   !group.edit(
                       a,
                       first.base(),
                       bent,
                       object,
                       scene
                   ) &&
                   group.items().at(a).profile().bends.empty();
        }
    );

    runner.run(
        "Joint survives an invalid pose and recovers after reset",
        [&]
        {
            auto group = initial;

            auto bent = p;

            bent.bends = {
                {2, 4, 7}
            };

            auto moved = object;

            auto pose = moved.transform().pose();

            pose.translation.z = -3;

            moved.setPose(pose);

            return group.edit(
                       a,
                       first.base(),
                       bent,
                       object,
                       scene
                   ) &&
                   group.status(a, moved, scene) ==
                       Approach::Invalid &&
                   group.status(a, object, scene) ==
                       Approach::Clear &&
                   group.items().at(a).profile().bends.size() == 1;
        }
    );

    runner.run(
        "A bent shaft clips an off-axis model triangle",
        [&]
        {
            auto mesh = part;

            const auto i = mesh.addVertex({8.5, 6, 6});
            const auto j = mesh.addVertex({8.7, 6, 6});
            const auto k = mesh.addVertex({8.5, 6.2, 6});

            mesh.addFace(i, j, k);

            const ObjectState owner(
                mesh,
                geometry::boundingBox(mesh).value()
            );

            auto bent = p;

            bent.bends = {
                {8, 6, 5},
                {8, 6, 7}
            };

            const auto target = SupportAnchor::pick(
                owner,
                {{4, 6, 0}, {0, 0, 1}, 20}
            ).value();

            const Support route(
                target,
                ProjectedBase{},
                bent
            );

            return route.approach(owner, scene) ==
                       Approach::Clear &&
                   route.clearance(owner, scene) ==
                       Approach::ModelHit;
        }
    );

    runner.run(
        "Failed search preserves the selected support",
        [&]
        {
            auto group = initial;

            group.select(a);

            const Support outside(
                first.anchor(),
                FixedBase{16, 0},
                p
            );

            return !group.suggest(
                       outside,
                       object,
                       scene,
                       a
                   ) &&
                   group.selected() == a &&
                   group.items().size() == 2;
        }
    );

    // =========================================================
    // SHARED SCENE HISTORY
    // =========================================================

    using D = PoseHistory::Direction;

    runner.run(
        "Pose and support operations share one timeline",
        [&]
        {
            auto owner = object;

            PoseHistory h;

            SupportCollection g;

            h.reset(owner.transform().pose());

            const auto step = [&](D d)
            {
                return h.restore(
                    d,
                    [&](const auto& pose)
                    {
                        owner.setPose(pose);
                    },
                    &g
                );
            };

            if (!h.change(g, first, owner, scene))
            {
                return false;
            }

            const auto id = g.selected().value();

            auto pose = h.current();

            pose.translation.z = 2;

            owner.setPose(pose);

            h.record(pose);

            return h.change(g, second, owner, scene) &&
                   h.change(
                       g,
                       std::nullopt,
                       owner,
                       scene
                   ) &&
                   g.items().empty() &&
                   step(D::Undo) &&
                   g.selected() == id &&
                   g.items().at(id).anchor().weights() ==
                       second.anchor().weights() &&
                   step(D::Undo) &&
                   g.items().at(id).anchor().weights() ==
                       first.anchor().weights() &&
                   step(D::Undo) &&
                   owner.transform().pose().translation.z == 0 &&
                   step(D::Undo) &&
                   g.items().empty() &&
                   !step(D::Undo) &&
                   step(D::Redo) &&
                   step(D::Redo) &&
                   step(D::Redo) &&
                   owner.transform().pose().translation.z == 2 &&
                   step(D::Redo) &&
                   g.items().empty();
        }
    );

    runner.run(
        "Rejected edit preserves redo and a new branch keeps unique IDs",
        [&]
        {
            PoseHistory h;

            SupportCollection g;

            const auto step = [&](D d)
            {
                return h.restore(
                    d,
                    [](auto) {},
                    &g
                );
            };

            const Support bad(
                first.anchor(),
                FixedBase{16, 0},
                p
            );

            return h.change(g, first, object, scene) &&
                   step(D::Undo) &&
                   !h.change(g, bad, object, scene) &&
                   step(D::Redo) &&
                   step(D::Undo) &&
                   h.change(g, second, object, scene) &&
                   g.selected().value() == 2 &&
                   !step(D::Redo);
        }
    );

    runner.run(
        "Support history wraps at 100 operations and resets on import",
        [&]
        {
            PoseHistory h;

            SupportCollection g;

            for (int i = 0; i < 110; ++i)
            {
                if (!h.change(
                        g,
                        i % 2 ? second : first,
                        object,
                        scene
                    ))
                {
                    return false;
                }
            }

            for (int i = 0; i < 100; ++i)
            {
                if (!h.restore(
                        D::Undo,
                        [](auto) {},
                        &g
                    ))
                {
                    return false;
                }
            }

            if (h.restore(
                    D::Undo,
                    [](auto) {},
                    &g
                ))
            {
                return false;
            }

            h.reset({});

            return !h.restore(
                D::Redo,
                [](auto) {},
                &g
            );
        }
    );

    const auto layers = [](double roof)
    {
        geometry::Mesh mesh;
        for (double z : {10.0, roof})
        {
            const auto i = mesh.addVertex({-4, -4, z});
            mesh.addVertex({4, -4, z});
            mesh.addVertex({0, 4, z});
            mesh.addFace(i, i + 1, i + 2);
        }
        return mesh;
    };

    const auto stack = layers(18);
    const ObjectState owner(stack, geometry::boundingBox(stack).value());
    const geometry::PickRay ray{{0, 0, 22}, {0, 0, -1}, 30};
    const auto target = SupportAnchor::pick(owner, ray, {0, 0, 1, -12}).value();

    SupportProfile route = p;
    route.spatial = true;
    route.bends = {{10, 0, 15}};
    const FixedBase foot{10, 0};
    const Support spatial(target, foot, route);

    runner.run("Cutaway keeps original face IDs and includes its boundary", [&]
    {
        return SupportAnchor::pick(owner, ray).value().faceIndex() == 1 &&
               target.faceIndex() == 0 && target.worldPoint(owner).value().z == 10 &&
               SupportAnchor::pick(owner, ray, {0, 0, 1, -10}).value().faceIndex() == 0 &&
               !SupportAnchor::pick(owner, ray, {0, 0, 1, -9});
    });

    runner.run("Horizontal bridge and descending tip form one closed body", [&]
    {
        const auto body = spatial.evaluate(owner, scene);
        if (!body.ready() || spatial.clearance(owner, scene) != Approach::Clear)
        {
            return false;
        }
        const auto report = geometry::analyzeTopology(*body.mesh);
        return report.componentCount == 1 && !report.boundaryEdgeCount &&
               !report.nonManifoldEdgeCount && !report.inconsistentWindingEdgeCount &&
               body.bounds.minimum.z == 0 && body.bounds.maximum.z == 16;
    });

    runner.run("All three presets are valid and retain the previous medium dimensions", [&]
    {
        const auto thin = supportPreset(SupportSize::Thin);
        const auto mid = supportPreset(SupportSize::Medium);
        const auto thick = supportPreset(SupportSize::Thick);
        for (const auto& profile : {thin, mid, thick})
        {
            const Support s(pick(4, 6), ProjectedBase{}, profile);
            const auto body = s.evaluate(object, scene);
            if (!body.ready() || body.aboveContact() ||
                s.clearance(object, scene) != Approach::Clear) return false;
        }
        return thin.shaftRadius < mid.shaftRadius && mid.shaftRadius < thick.shaftRadius &&
               mid.footRadius == 1.8 && mid.shaftRadius == 0.55 && mid.tipRadius == 0.25;
    });

    runner.run("Above-contact warning uses the solid and never rejects a clear route", [&]
    {
        SupportCollection g;
        const auto body = spatial.evaluate(owner, scene);
        if (!body.aboveContact() || body.bounds.maximum.z != 16 ||
            body.placement.axis->contact.z != 10) return false;
        const auto id = g.insert(spatial, owner, scene);
        return id && g.status(*id, owner, scene) == Approach::Clear &&
               g.items().at(*id).evaluate(owner, scene).aboveContact() &&
               g.check(spatial, owner, scene) == Approach::PeerHit;
    });

    runner.run("Hidden roof still blocks a spatial support", [&]
    {
        const auto roof = layers(13);
        const ObjectState part2(roof, geometry::boundingBox(roof).value());
        const auto hit = SupportAnchor::pick(part2, ray, {0, 0, 1, -12}).value();
        const Support bad(hit, foot, route);
        return bad.clearance(part2, scene) == Approach::Blocked;
    });

    runner.run("Spatial suggestion passes the full collision check", [&]
    {
        SupportCollection g;
        const Support seed(target, ProjectedBase{}, route);
        const auto found = g.suggest(seed, owner, scene);
        return found && g.insert(*found, owner, scene).has_value();
    });

    runner.run("A folded shaft cannot pass through its own upright", [&]
    {
        auto loop = route;
        loop.bends = {{10, 0, 13}, {5, 0, 13}, {5, 0, 8},
                      {14, 0, 8}, {14, 0, 15}};
        const Support bad(target, foot, loop);
        return bad.clearance(owner, scene) == Approach::SelfHit;
    });

    runner.run("Repeated joints and nonfinite coordinates are rejected", [&]
    {
        auto bad = route;
        bad.bends.push_back(bad.bends.front());
        const Support duplicate(target, foot, bad);
        bad.bends.back().z = std::numeric_limits<double>::infinity();
        return !duplicate.evaluate(owner, scene).ready() &&
               !Support(target, foot, bad).evaluate(owner, scene).ready();
    });

    runner.run("A hidden off-axis roof hits the bridge wall", [&]
    {
        const auto roof = layers(15.5);
        const ObjectState part2(roof, geometry::boundingBox(roof).value());
        const auto hit = SupportAnchor::pick(part2, ray, {0, 0, 1, -12}).value();
        const Support bad(hit, foot, route);
        return bad.approach(part2, scene) == Approach::Clear &&
               bad.clearance(part2, scene) == Approach::ModelHit;
    });

    runner.run("Rotating about the contact invalidates the spatial mesh", [&]
    {
        auto copy = object;
        auto local = route;
        local.bends = {{-6, 8, 7}};
        const Support s(pick(8, 8), FixedBase{-6, 8}, local);
        const auto before = s.evaluate(copy, scene);
        auto pose = copy.transform().pose();
        pose.rotation = math::Quaternion::fromAxisAngle({0, 1, 0}, 0.2);
        copy.setPose(pose);
        const auto after = s.evaluate(copy, scene);
        return before.ready() && after.ready() && before.mesh != after.mesh;
    });

    runner.run("A lateral contact accepts a horizontal tip", [&]
    {
        geometry::Mesh wall;
        wall.addVertex({0, -6, 4});
        wall.addVertex({0, 6, 4});
        wall.addVertex({0, 0, 16});
        wall.addFace(0, 1, 2);
        const ObjectState side(wall, geometry::boundingBox(wall).value());
        const auto hit = SupportAnchor::pick(side, {{2, 0, 10}, {-1, 0, 0}, 4}).value();
        auto lateral = route;
        lateral.bends = {{10, 0, 10}};
        return Support(hit, foot, lateral).clearance(side, scene) == Approach::Clear;
    });

    runner.run("A spatial bridge cannot cross another support", [&]
    {
        SupportCollection g;
        auto other = route;
        other.bends = {{5, 10, 15}, {5, -2.5, 15}};
        const auto hit = SupportAnchor::pick(
            owner, {{0, -2.5, 12}, {0, 0, -1}, 5}
        ).value();
        const Support peer(hit, FixedBase{5, 10}, other);
        return g.insert(spatial, owner, scene) &&
               g.check(peer, owner, scene) == Approach::PeerHit;
    });

    runner.run("Discarding redo releases unreachable support definitions", [&]
    {
        PoseHistory history;
        SupportCollection group;
        const auto token = object.identity();
        const auto baseline = token.use_count();
        if (!history.change(group, first, object, scene) ||
            !history.change(group, second, object, scene) ||
            !history.restore(D::Undo, [](auto) {}, &group) ||
            !history.restore(D::Undo, [](auto) {}, &group)) return false;
        auto pose = history.current();
        pose.translation.x = 2;
        history.record(pose);
        return token.use_count() == baseline &&
               !history.restore(D::Redo, [](auto) {}, &group);
    });

    runner.run("Advancing the history baseline releases its incoming edge", [&]
    {
        PoseHistory history;
        SupportCollection group;
        const auto token = object.identity();
        const auto baseline = token.use_count();
        if (!history.change(group, first, object, scene) ||
            !history.change(group, std::nullopt, object, scene)) return false;
        for (int i = 1; i <= 100; ++i)
        {
            auto pose = history.current();
            pose.translation.x = i;
            history.record(pose);
        }
        return token.use_count() == baseline;
    });

    runner.run("BVH retains an off-axis obstacle after an affine pose change", [&]
    {
        auto model = part;
        for (int i = 0; i < 80; ++i)
        {
            const double x = i == 45 ? 4.3 : 100.0 + i;
            const auto k = model.addVertex({x, 6, 6});
            model.addVertex({x + 0.1, 6, 6});
            model.addVertex({x, 6.1, 6});
            model.addFace(k, k + 1, k + 2);
        }
        ObjectState part2(model, geometry::boundingBox(model).value());
        const auto hit = SupportAnchor::pick(
            part2, {{4, 6, 0}, {0, 0, 1}, 25}
        ).value();
        const Support body(hit, ProjectedBase{}, p);
        auto pose = part2.transform().pose();
        pose.rotation = math::Quaternion::fromAxisAngle({0, 0, 1}, 0.75);
        pose.scale = {1.2, 0.7, 1};
        pose.translation = {1, 3, 0};
        part2.setPose(pose);
        SceneState large;
        large.applyPrintVolume({500, 500, 25});
        return body.approach(part2, large) == Approach::Clear &&
               body.clearance(part2, large) == Approach::ModelHit;
    });

    runner.run("An unobstructed spatial island needs no user bends or resizing", [&]
    {
        auto q = supportPreset(SupportSize::Medium);
        q.spatial = true;
        const Support seed(pick(4,6), ProjectedBase{}, q);
        SupportCollection g;
        const auto result = g.routeIsland(seed, object, scene);
        return result && result->profile().bends.empty() &&
               result->profile().shaftRadius == q.shaftRadius &&
               !result->profile().taperedContact && g.items().empty() &&
               result->anchor().weights() == seed.anchor().weights() &&
               g.check(*result, object, scene) == Approach::Clear;
    });

    runner.run("A low island automatically fits smaller dimensions without moving the tip", [&]
    {
        auto copy = object;
        auto pose = copy.transform().pose();
        pose.translation.z = -10;
        copy.setPose(pose);
        const auto hit = SupportAnchor::pick(copy, {{4,6,0},{0,0,1},5}).value();
        auto q = supportPreset(SupportSize::Thick);
        q.spatial = true;
        q.bends.push_back({4,6,8});
        SupportCollection g;
        const Support seed(hit, ProjectedBase{}, q);
        const auto result = g.routeIsland(seed, copy, scene);
        if (!result || result->profile().shaftRadius >= q.shaftRadius ||
            seed.profile().bends.size()!=1 || !result->profile().bends.empty()) return false;
        const auto body = result->evaluate(copy, scene);
        return body.ready() && !body.aboveContact() && result->profile().spatial &&
               body.mesh->vertices()[1].z == hit.worldPoint(copy)->z &&
               g.insert(*result, copy, scene).has_value();
    });

    runner.run("Five alternating obstacles require a genuine multi-joint detour", [&]
    {
        geometry::Mesh maze;
        const auto wall = [&](double left, double right, double height)
        {
            const auto k = maze.addVertex({left, -8, height});
            maze.addVertex({left, 8, height});
            maze.addVertex({right, 8, height});
            maze.addVertex({right, -8, height});
            maze.addFace(k, k+1, k+2);
            maze.addFace(k+2, k+3, k);
        };
        wall(-8, 8, 14);
        for (int i=0; i<5; ++i)
            wall(i%2 ? -0.35 : -8, i%2 ? 8 : 0.35, 11-2.0*i);
        ObjectState local(maze, geometry::boundingBox(maze).value());
        const auto hit = SupportAnchor::pick(local, {{0,0,13},{0,0,1},2}).value();
        SceneState narrow;
        narrow.applyPrintVolume({7,2.4,16});
        SupportProfile q{0.9,0.22,0.11,0.20,0.25,0.25,0.12,24};
        q.spatial = true;
        SupportCollection g;
        const auto result = g.routeIsland(Support(hit, ProjectedBase{}, q), local, narrow);
        if (!result || result->profile().bends.size() < 4 ||
            result->evaluate(local, narrow).aboveContact()) return false;
        double z = 0;
        for (const auto& b : result->profile().bends)
        {
            if (!(z < b.z && b.z < 14)) return false;
            z = b.z;
        }
        return g.insert(*result,local,narrow).has_value();
    });

    runner.run("A tapered tip is closed and carries its apex on the original contact", [&]
    {
        auto q = supportPreset(SupportSize::Thin);
        q.spatial = q.taperedContact = true;
        const Support item(pick(4,6),ProjectedBase{},q);
        const auto body = item.evaluate(object,scene);
        if (!body.ready() || body.aboveContact()) return false;
        const auto report = geometry::analyzeTopology(*body.mesh);
        return report.nonManifoldEdgeCount==0 && report.inconsistentWindingEdgeCount==0 &&
               report.boundaryEdgeCount==0 && body.mesh->vertices()[1].z==12 &&
               item.clearance(object,scene)==Approach::Clear;
    });

    runner.run("An off-axis face inside the terminal cone is a collision", [&]
    {
        auto mesh = part;
        const auto k = mesh.addVertex({4.012,6.000,11.96});
        mesh.addVertex({4.022,6.000,11.96});
        mesh.addVertex({4.012,6.010,11.96});
        mesh.addFace(k,k+1,k+2);
        const ObjectState local(mesh, geometry::boundingBox(mesh).value());
        const auto hit = SupportAnchor::pick(local, {{4,6,0},{0,0,1},20}).value();
        auto q = supportPreset(SupportSize::Thin);
        q.spatial = q.taperedContact = true;
        const Support item(hit,ProjectedBase{},q);
        return item.approach(local,scene)==Approach::Clear &&
               item.clearance(local,scene)==Approach::ModelHit;
    });

    runner.run("An obstacle near the rim can be cleared without moving the anchor", [&]
    {
        auto mesh = part;
        const auto k = mesh.addVertex({4.10,6.000,11.98});
        mesh.addVertex({4.12,6.000,11.98});
        mesh.addVertex({4.10,6.010,11.98});
        mesh.addFace(k,k+1,k+2);
        const ObjectState local(mesh, geometry::boundingBox(mesh).value());
        const auto hit = SupportAnchor::pick(local, {{4,6,0},{0,0,1},20}).value();
        auto q = supportPreset(SupportSize::Thin);
        q.spatial = true;
        SupportCollection g;
        const Support seed(hit,ProjectedBase{},q);
        const auto result = g.routeIsland(seed,local,scene);
        return g.check(seed,local,scene)==Approach::ModelHit &&
               result && result->profile().taperedContact &&
               result->anchor().faceIndex()==hit.faceIndex() &&
               g.check(*result,local,scene)==Approach::Clear;
    });

    runner.run("A sealed sheet never permits a route through the model", [&]
    {
        auto mesh = part;
        auto k = mesh.addVertex({-40,-40,5});
        mesh.addVertex({-40,40,5});
        mesh.addVertex({40,40,5});
        mesh.addVertex({40,-40,5});
        mesh.addFace(k,k+1,k+2);
        mesh.addFace(k,k+2,k+3);
        const ObjectState local(mesh,geometry::boundingBox(mesh).value());
        const auto hit = SupportAnchor::pick(local,{{4,6,9},{0,0,1},6}).value();
        auto q = supportPreset(SupportSize::Thin);
        q.spatial = true;
        SupportCollection g;
        return !g.routeIsland(Support(hit,ProjectedBase{},q),local,scene) && g.items().empty();
    });

    runner.run("Fixed bases and existing supports remain constraints during search", [&]
    {
        auto q = supportPreset(SupportSize::Thin);
        q.spatial = true;
        SupportCollection g;
        const Support seed(pick(4,6),FixedBase{3,6},q);
        const auto found = g.routeIsland(seed,object,scene);
        if (!found || std::get<FixedBase>(found->base()).x!=3) return false;
        const auto id = g.insert(*found,object,scene);
        if (!id || !g.select(id)) return false;
        return !g.routeIsland(seed,object,scene) && g.selected()==id && g.items().size()==1 &&
               g.routeIsland(seed,object,scene,{},id).has_value();
    });

    runner.run("Cancelled, stale and standard requests never change the collection", [&]
    {
        auto q = supportPreset(SupportSize::Thin);
        q.spatial = true;
        const Support seed(pick(4,6),ProjectedBase{},q);
        SupportCollection g;
        std::stop_source stop;
        stop.request_stop();
        const ObjectState replacement(part, box);
        return !g.routeIsland(seed,object,scene,stop.get_token()) &&
               !g.routeIsland(first,object,scene) &&
               !g.routeIsland(seed,replacement,scene) && g.items().empty();
    });

    runner.run("Automatic approval checks every preceding section and the original XY", [&]
    {
        using namespace slicer::slicing;
        auto q = supportPreset(SupportSize::Thin);
        q.taperedContact = q.spatial = true;
        const auto hit = pick(4,6);
        const auto body = Support(hit,ProjectedBase{},q).evaluate(object,scene);
        const LayerPlan plan(16,0.05);
        MeshIsland marker{240,hit,hit.worldPoint(object).value()};
        if (!reachesIsland(body,plan,marker)) return false;
        std::stop_source cancel;
        cancel.request_stop();
        if (reachesIsland(body,plan,marker,cancel.get_token())) return false;
        marker.point.x += 0.4;
        return !reachesIsland(body,plan,marker);
    });

    runner.run("A gap beneath an otherwise matching contact cannot pass the layer check", [&]
    {
        using namespace slicer::slicing;
        auto q = supportPreset(SupportSize::Thin);
        q.spatial = true;
        const auto hit = pick(4,6);
        auto body = Support(hit,ProjectedBase{},q).evaluate(object,scene);
        if (!body.ready()) return false;
        // Keep only the terminal section. The previous plane hits the
        // support but no solid material connects it to the plate.
        body.mesh = std::make_shared<const geometry::Mesh>(
            geometry::makeFrustum({4,6,10},{4,6,12},{0.3,0.15,24},
                                  geometry::RingPlane::ParallelToBed));
        body.bounds = geometry::boundingBox(*body.mesh).value();
        const MeshIsland marker{240,hit,hit.worldPoint(object).value()};
        return !reachesIsland(body,LayerPlan(16,0.05),marker);
    });

    return runner.finish();
}