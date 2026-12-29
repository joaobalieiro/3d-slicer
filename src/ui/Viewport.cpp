#include "Viewport.hpp"
#include "TransformGizmo.hpp"
#include "render/Renderer.hpp"
#include "render/PlatformRenderer.hpp"
#include "render/PlatformFrame.hpp"
#include "render/SceneMatrices.hpp"
#include "geometry/Picking.hpp"

#include <QApplication>
#include <QDebug>
#include <QEvent>
#include <QOpenGLContext>
#include <QOpenGLVersionFunctionsFactory>
#include <QSurfaceFormat>
#include <QMouseEvent>
#include <QWheelEvent>
#include <QKeyEvent>
#include <QScopeGuard>

#include <cmath>
#include <exception>
#include <numbers>
#include <stdexcept>
#include <utility>

namespace
{
    // Minimum absolute Z component of a normalized
    // world-space ray used for planar dragging.
    //
    // Reject nearly horizontal rays to avoid excessively
    // large translations near the viewing horizon.
    constexpr double MIN_DRAG_Z = 0.02;

    // Angular displacement per logical mouse pixel.
    constexpr double ORBIT_SENSITIVITY = 0.005;

    // Qt wheel angle deltas use eighths of a degree.
    // A conventional 15-degree wheel step equals 120 units.
    constexpr double WHEEL_UNITS_PER_STEP = 120.0;

    // Fallback scaling for devices that provide
    // pixel-based scrolling without vertical angle deltas.
    constexpr double SCROLL_PIXELS_PER_STEP = 120.0;
}

Viewport::Viewport(QWidget* parent)
    : QOpenGLWidget(parent)
{
    // Allow keyboard commands after mouse interaction
    // and through normal keyboard focus navigation.
    setFocusPolicy(Qt::StrongFocus);

    // Receive cursor movement events even when no mouse
    // button is pressed, enabling gizmo hover feedback.
    setMouseTracking(true);

    // Create the graphical overlay independently of the
    // OpenGL context and imported mesh resources.
    m_transformGizmo = new TransformGizmo(this);

    m_transformGizmo->setGeometry(rect());

    m_transformGizmo->raise();
}

Viewport::~Viewport()
{
    cleanupGL();
}

// =============================================================
// ACTIVE MODEL MANAGEMENT
// =============================================================

const slicer::io::ImportedModel*
Viewport::activeModel() const noexcept
{
    return m_model.get();
}

// =============================================================
// SESSION PRINT VOLUME
// =============================================================

void Viewport::applyPrintVolume(
    slicer::math::Vector3 dimensions
)
{
    // Commit the complete volume before notifying observers.
    // Invalid dimensions leave the previous state untouched.
    m_scene.applyPrintVolume(dimensions);

    emit printVolumeChanged();

    // Schedule a repaint without modifying camera framing,
    // mesh buffers or the current transformation history.
    update();
}

void Viewport::clearPrintVolume()
{
    // Clearing machine limits must remain independent of
    // the imported model and its current transformation.
    m_scene.clearPrintVolume();

    emit printVolumeChanged();

    update();
}

// =============================================================
// TRANSACTIONAL POSE INSTALLATION
// =============================================================

void Viewport::installPose(
    const slicer::scene::Transform::Pose& pose
)
{
    if (!m_object || !m_model || !m_renderer)
    {
        throw std::logic_error(
            "No active renderable object is available."
        );
    }

    // Copy only the spatial state and its non-owning mesh
    // reference. Vertex and face containers remain shared
    // with the original immutable imported model.
    auto candidate =
        std::make_unique<slicer::scene::ObjectState>(
            *m_object
        );

    candidate->setPose(pose);

    // Reject transformations that cannot be represented
    // by the current camera and GPU matrix configuration.
    validateCameraForRendering(
        m_camera,
        candidate.get()
    );

    // Commit only after all numerical validation succeeds.
    // The original renderer and VBO remain unchanged.
    m_object.swap(candidate);
}

// =============================================================
// PUBLIC TRANSFORMATION COMMIT
// =============================================================

void Viewport::setObjectPose(
    const slicer::scene::Transform::Pose& pose
)
{
    // Complete all geometric and graphical validation
    // before modifying transformation history.
    installPose(pose);

    // Continuous mouse interactions produce multiple
    // intermediate poses but only one history entry.
    //
    // Their final state is recorded by endObjectDrag().
    if (!m_drag)
    {
        m_history.record(
            m_object->transform().pose()
        );
    }

    // Notify dependent controls only after the validated
    // spatial state has been committed successfully.
    emit transformStateChanged();

    update();
}

// =============================================================
// GEOMETRIC OBJECT PLACEMENT
// =============================================================

void Viewport::placeSelectedObject(
    slicer::scene::Placement action
)
{
    if (
        !isObjectSelected() ||
        !m_model ||
        !m_object ||
        !m_renderer
    )
    {
        throw std::logic_error(
            "No selected renderable object is available."
        );
    }

    // Finish any previous graphical manipulation before
    // applying an independent placement operation.
    endObjectDrag();

    // Compute the complete candidate without modifying
    // the currently validated object state.
    const auto candidate =
        slicer::scene::makePlacementPose(
            m_model->imported.mesh,
            m_object->transform(),
            action
        );

    const auto current =
        m_object->transform().pose();

    // Placement operations are idempotent.
    // Avoid rebuilding matrices and cached bounds when
    // the requested alignment is already satisfied.
    if (
        candidate.translation.x ==
            current.translation.x &&
        candidate.translation.y ==
            current.translation.y &&
        candidate.translation.z ==
            current.translation.z
    )
    {
        return;
    }

    // Reuse the existing transactional transformation
    // pipeline, including camera validation, world-space
    // bounds updates and graphical synchronization.
    setObjectPose(candidate);
}

// =============================================================
// OBJECT SELECTION
// =============================================================

void Viewport::selectObjectAt(
    const QPointF& position,
    bool preview)
{
    if (
        !m_model ||
        !m_object ||
        !m_renderer ||
        !m_referenceBounds ||
        width() <= 0 ||
        height() <= 0
    )
    {
        return;
    }

    try
    {
        const double viewportWidth =
            static_cast<double>(width());

        const double viewportHeight =
            static_cast<double>(height());

        // Ignore coordinates outside the logical viewport.
        if (
            position.x() < 0.0 ||
            position.y() < 0.0 ||
            position.x() >= viewportWidth ||
            position.y() >= viewportHeight
        )
        {
            return;
        }

        // Qt uses a top-left origin with Y increasing downwards.
        // OpenGL NDC uses positive Y upwards.
        //
        // Cursor coordinates and viewport dimensions are both
        // expressed in logical pixels, preserving high-DPI behavior.
        const double ndcX =
            2.0 * position.x() / viewportWidth - 1.0;

        const double ndcY =
            1.0 - 2.0 * position.y() / viewportHeight;

        const double aspectRatio =
            viewportWidth / viewportHeight;

        // Picking and rendering must share the same
        // clipping interval.
        const auto supportFrame =
            slicer::render::prepareSupportFrame(
                *m_referenceBounds,
                m_object.get(),
                m_scene,
                m_supports,
                m_supportPreview,
                m_supports.selected()
            );

        const auto matrices =
            slicer::render::prepareSceneMatrices(
                m_camera,
                aspectRatio,
                supportFrame.bounds,
                m_object.get()
            );

        const auto ray =
            slicer::geometry::makePickRay(
                ndcX,
                ndcY,
                matrices.view,
                matrices.projection
            );

        // =====================================================
        // TEMPORARY SUPPORT PREVIEW
        // =====================================================

        if (preview)
        {
            using namespace slicer::scene;

            const auto anchor = SupportAnchor::pick(
                *m_object,
                ray,
                m_cut
            );

            if (anchor)
            {
                emit supportPicked(*anchor);
            }
            else
            {
                emit supportCancelled();
            }

            return;
        }

        // =====================================================
        // REGULAR OBJECT SELECTION
        // =====================================================

        const auto hit =
            slicer::geometry::pickFace(
                m_model->imported.mesh,
                m_object->transform().inverseMatrix(),
                ray,
                &m_model->bounds,
                m_cut,
                m_object->faceTree()
            );

        // =====================================================
        // SUPPORT SELECTION
        // =====================================================

        const auto support = supportFrame.pick(
            ray,
            hit
        );

        if (support ||
            m_supports.selected() ||
            m_supportPreview)
        {
            m_supportPreview.reset();

            m_supports.select(support);

            m_node = 0;

            emit supportsChanged(
                support.has_value()
            );

            update();
        }

        if (support)
        {
            return;
        }

        const bool selected = hit.has_value();

        // =====================================================
        // PLANAR DRAG INITIALIZATION
        // =====================================================

        // Reuse the closest visible intersection obtained
        // during object selection.
        //
        // The original contact point remains attached to
        // the cursor throughout the drag, preventing the
        // object from jumping to its center or pivot.
        if (
            hit &&
            std::abs(ray.direction.z) >= MIN_DRAG_Z
        )
        {
            const auto anchor = slicer::math::add(
                ray.origin,
                slicer::math::scale(
                    ray.direction,
                    hit->distance
                )
            );

            m_drag = ObjectDrag{
                position,
                anchor,
                m_object->transform().pose().translation,
                matrices.view,
                matrices.projection
            };
        }

        // Commit only after all geometric operations succeed.
        // Repaint only when the visible selection changes.
        if (selected != m_objectSelected)
        {
            m_objectSelected = selected;

            emit transformStateChanged();

            update();
        }
    }
    catch (const std::exception& error)
    {
        qWarning() << "Object selection failed:"
                   << error.what();
    }
}

// =============================================================
// MOUSE INPUT DISPATCH
// =============================================================

// =============================================================
// GIZMO INTERACTION INITIALIZATION
// =============================================================

bool Viewport::beginGizmoDrag(const QPointF& position)
{
    if (
        !m_transformGizmo ||
        m_supportPreview ||
        !isObjectSelected() ||
        !m_renderer ||
        !m_functionsReady
    )
    {
        return false;
    }

    // Synchronize before picking so the interaction uses
    // the latest committed transformation even when a
    // scheduled repaint has not yet occurred.
    m_transformGizmo->synchronize(
        m_camera,
        &m_object->transform()
    );

    // Capture the original transformation before starting
    // either translation or rotation.
    const auto pose =
        m_object->transform().pose();

    ObjectDrag candidate{};

    candidate.press = position;

    candidate.translation = pose.translation;

    candidate.initialRotation = pose.rotation;

    // =========================================================
    // TRANSLATION ARROW PICKING
    // =========================================================

    const auto axis =
        m_transformGizmo->pickTranslationAxis(
            position
        );

    if (axis)
    {
        candidate.axis = axis;

        m_drag = candidate;

        m_transformGizmo->setHighlightedAxis(
            axis->axis,
            false
        );

        return true;
    }

    // =========================================================
    // ROTATION RING PICKING
    // =========================================================

    const auto rotation =
        m_transformGizmo->pickRotationRing(
            position
        );

    if (rotation)
    {
        candidate.rotation = rotation;

        m_drag = candidate;

        m_transformGizmo->setHighlightedAxis(
            rotation->axis,
            true
        );

        return true;
    }

    // No graphical manipulator was selected.
    // Allow the existing mesh picking path to proceed.
    return false;
}

// =============================================================
// CONSTRAINED WORLD-AXIS TRANSLATION
// =============================================================

void Viewport::dragAlongAxis(const QPointF& position)
{
    if (
        !m_drag ||
        !m_drag->axis ||
        !isObjectSelected()
    )
    {
        return;
    }

    const auto& drag = *m_drag;

    const auto& axis = *drag.axis;

    const QPointF delta =
        position - drag.press;

    const auto displacement =
        axis.displacementMm(delta);

    if (!displacement)
    {
        return;
    }

    // Start from the original world translation.
    // Only the selected coordinate may change.
    auto translation = drag.translation;

    switch (axis.axis)
    {
        case 0:
            translation.x += *displacement;
            break;

        case 1:
            translation.y += *displacement;
            break;

        case 2:
            translation.z += *displacement;
            break;

        default:
            return;
    }

    if (
        !std::isfinite(translation.x) ||
        !std::isfinite(translation.y) ||
        !std::isfinite(translation.z)
    )
    {
        return;
    }

    auto pose = m_object->transform().pose();

    // Avoid redundant object bounds calculations,
    // matrix validation and graphical updates.
    if (
        pose.translation.x == translation.x &&
        pose.translation.y == translation.y &&
        pose.translation.z == translation.z
    )
    {
        return;
    }

    pose.translation = translation;

    // Reuse the existing transactional transformation
    // pipeline, including numerical panel synchronization.
    setObjectPose(pose);
}

// =============================================================
// CONSTRAINED WORLD-AXIS ROTATION
// =============================================================

void Viewport::dragAroundAxis(
    const QPointF& position
)
{
    if (
        !m_drag ||
        !m_drag->rotation ||
        !isObjectSelected()
    )
    {
        return;
    }

    const auto& drag = *m_drag;

    const auto& rotation = *drag.rotation;

    // =========================================================
    // ROTATION TRAJECTORY VALIDATION
    // =========================================================

    // Angular orientation becomes undefined at the projected
    // pivot. A trajectory crossing this region could otherwise
    // generate an unintended rotation close to 180 degrees.
    //
    // Finish the interaction at the last valid orientation.
    if (rotation.crossesPivot(position))
    {
        endObjectDrag();

        return;
    }

    // Preserve the latest valid cursor sample independently
    // of whether the resulting angle changes.
    m_drag->rotation->lastPosition = position;

    const auto displacement =
        rotation.displacementRadians(position);

    if (!displacement)
    {
        return;
    }

    // Avoid redundant transformation validation and
    // graphical updates when the angle is unchanged.
    if (
        *displacement ==
        rotation.accumulatedAngle
    )
    {
        return;
    }

    // =========================================================
    // WORLD ROTATION AXIS
    // =========================================================

    slicer::math::Vector3 axis{};

    switch (rotation.axis)
    {
        case 0:
            axis.x = 1.0;
            break;

        case 1:
            axis.y = 1.0;
            break;

        case 2:
            axis.z = 1.0;
            break;

        default:
            return;
    }

    // =========================================================
    // ABSOLUTE QUATERNION COMPOSITION
    // =========================================================

    // Reduce the angle before evaluating trigonometric
    // functions while preserving continuous drag tracking.
    constexpr double fullTurn =
        2.0 * std::numbers::pi;

    const double reducedAngle =
        std::remainder(
            *displacement,
            fullTurn
        );

    auto pose = m_object->transform().pose();

    // =========================================================
    // EXACT ORIENTATION RESTORATION
    // =========================================================

    // Mouse-generated angular tolerance in radians.
    //
    // Restricted to graphical manipulation so deliberately
    // small numerical edits retain their original precision.
    constexpr double RETURN_TOLERANCE = 1.0e-12;

    if (
        std::abs(reducedAngle) <= RETURN_TOLERANCE
    )
    {
        // Preserve the exact original quaternion after
        // returning to the initial angular position or
        // completing an integer number of revolutions.
        //
        // Avoid unnecessary quaternion normalization and
        // insignificant floating-point history entries.
        pose.rotation = drag.initialRotation;
    }
    else
    {
        const auto deltaRotation =
            slicer::math::Quaternion::fromAxisAngle(
                axis,
                reducedAngle
            );

        // Left multiplication applies the rotation in
        // world coordinates independently of local axes.
        //
        // Reconstruct from the initial orientation to
        // prevent cumulative quaternion drift.
        pose.rotation = deltaRotation.compose(
            drag.initialRotation
        );
    }

    // Preserve the original translation, scale and pivot.
    // The existing transformation pipeline validates the
    // candidate before replacing the active object state.
    setObjectPose(pose);

    // Update angular continuity only after a successful
    // transformation commit.
    if (m_drag && m_drag->rotation)
    {
        m_drag->rotation->accumulatedAngle =
            *displacement;
    }
}

// =============================================================
// OBJECT INTERACTION FINALIZATION
// =============================================================

void Viewport::endObjectDrag()
{
    // Commit the final validated transformation exactly
    // once for each completed mouse interaction.
    //
    // Intermediate planar translations, constrained axis
    // movements and rotations remain part of the same edit.
    //
    // A simple selection click never activates a drag.
    if (
        m_drag &&
        m_drag->active &&
        m_object
    )
    {
        m_history.record(
            m_object->transform().pose()
        );
    }

    m_drag.reset();

    if (m_transformGizmo)
    {
        m_transformGizmo->setHighlightedAxis(
            std::nullopt
        );
    }
}

// =============================================================
// OBJECT INTERACTION CANCELLATION
// =============================================================

void Viewport::cancelObjectDrag()
{
    if (!m_drag || !m_drag->active)
    {
        endObjectDrag();

        return;
    }

    try
    {
        // Restore the last committed transformation through
        // the existing transactional validation pipeline.
        //
        // Direct installation preserves the history cursor
        // and any currently available redo operations.
        installPose(
            m_history.current()
        );
    }
    catch (const std::exception& error)
    {
        // If restoration fails, preserve the last validated
        // preview as a regular undoable transformation.
        endObjectDrag();

        qWarning()
            << "Drag cancellation failed:"
            << error.what();

        return;
    }

    // Prevent endObjectDrag() from recording the restored
    // transformation as a new user operation.
    m_drag->active = false;

    endObjectDrag();

    // Synchronize numerical controls and graphical feedback
    // after completing the restoration.
    emit transformStateChanged();

    update();
}

// =============================================================
// INTERACTION EVENT MANAGEMENT
// =============================================================

// =============================================================
// SUPPORT GIZMO SYNCHRONIZATION
// =============================================================

bool Viewport::syncSupport()
{
    const auto id = m_supports.selected();

    const auto& preview = activeSupportPreview();
    if ((!id && !preview) || !m_object || !m_transformGizmo)
    {
        return false;
    }

    try
    {
        const auto& s = preview ? *preview : m_supports.items().at(*id);

        const auto placement =
            slicer::scene::evaluateSupportBase(
                s.anchor(),
                *m_object,
                s.base(),
                s.profile().footRadius,
                m_scene
            );

        if (!placement.axis)
        {
            return false;
        }

        // Ordered control points in world millimeters.
        auto points = s.profile().bends;

        points.insert(
            points.begin(),
            placement.axis->base
        );

        points.push_back(
            placement.axis->contact
        );

        if (m_node >= points.size())
        {
            m_node = 0;
        }

        // Project with the same camera and logical
        // viewport dimensions used by the object gizmo.
        const auto view = m_camera.viewMatrix();

        const auto f =
            0.5 * height() /
            std::tan(
                m_camera.verticalFovRadians() / 2
            );

        std::vector<QPointF> screen;

        for (const auto& p : points)
        {
            const auto q =
                slicer::math::transformPoint(
                    view,
                    p
                );

            if (!(q.z < -1e-9))
            {
                return false;
            }

            screen.emplace_back(
                width() * 0.5 - f * q.x / q.z,
                height() * 0.5 + f * q.y / q.z
            );
        }

        using Approach = slicer::scene::Support::Approach;
        const bool bad = (m_grab && m_grab->bad) ||
            (preview
                ? m_supports.check(s, *m_object, m_scene, id)
                : m_supports.status(*id, *m_object, m_scene)) != Approach::Clear;

        // Reuse the original world-axis gizmo projection.
        const slicer::scene::Transform pivot(
            points[m_node]
        );

        m_transformGizmo->synchronize(
            m_camera,
            &pivot,
            std::move(screen),
            m_node,
            bad
        );

        return true;
    }
    catch (const std::exception& e)
    {
        qWarning() << e.what();

        return false;
    }
}

// =============================================================
// SUPPORT DRAG PREVIEW
// =============================================================

void Viewport::moveSupport(QPointF point)
{
    using namespace slicer;
    using namespace slicer::scene;

    auto& g = *m_grab;

    g.candidate.reset();
    g.bad = false;

    update();

    const auto delta = point - g.press;

    // Distinguish selecting a control point from
    // intentionally dragging it.
    if (
        delta.manhattanLength() <
        QApplication::startDragDistance()
    )
    {
        return;
    }

    g.bad = true;

    if (!rect().contains(point.toPoint()))
    {
        return;
    }

    const auto id = m_supports.selected();

    // Always use the press-time definition, including unsaved joints.
    const auto& s = m_supportPreview
        ? *m_supportPreview
        : m_supports.items().at(*id);

    auto profile = s.profile();

    auto base = s.base();

    auto target = s.anchor();

    const auto ray = [&](QPointF p)
    {
        return geometry::makePickRay(
            2 * p.x() / width() - 1,
            1 - 2 * p.y() / height(),
            g.view,
            g.projection
        );
    };

    // =========================================================
    // SURFACE-CONSTRAINED TIP
    // =========================================================

    if (m_node == profile.bends.size() + 1)
    {
        const auto hit = SupportAnchor::pick(
            *m_object,
            ray(point),
            m_cut
        );

        if (!hit)
        {
            return;
        }

        // Preserve the original indexed mesh and
        // construct a new barycentric binding.
        target = *hit;
    }
    else
    {
        const auto placement = evaluateSupportBase(
            target,
            *m_object,
            base,
            profile.footRadius,
            m_scene
        );

        if (!placement.axis)
        {
            return;
        }

        auto p = m_node
            ? profile.bends.at(m_node - 1)
            : placement.axis->base;

        // =====================================================
        // AXIS-CONSTRAINED TRANSLATION
        // =====================================================

        if (g.axis)
        {
            const auto d =
                g.axis->displacementMm(delta);

            if (!d || *d == 0)
            {
                return;
            }

            if (g.axis->axis == 0)
            {
                p.x += *d;
            }

            if (g.axis->axis == 1)
            {
                p.y += *d;
            }

            if (g.axis->axis == 2)
            {
                p.z += *d;
            }
        }
        else
        {
            // =================================================
            // PLANAR TRANSLATION AT CONSTANT HEIGHT
            // =================================================

            const auto a = ray(g.press);
            const auto b = ray(point);

            if (std::abs(a.direction.z) < MIN_DRAG_Z ||
                std::abs(b.direction.z) < MIN_DRAG_Z)
            {
                return;
            }

            const auto xy = [&](
                const geometry::PickRay& r
            )
            {
                return math::add(
                    r.origin,
                    math::scale(
                        r.direction,
                        (p.z - r.origin.z) /
                            r.direction.z
                    )
                );
            };

            const auto offset = math::subtract(
                xy(b),
                xy(a)
            );

            p.x += offset.x;
            p.y += offset.y;
        }

        if (m_node)
        {
            profile.bends.at(m_node - 1) = p;
        }
        else
        {
            // Direct manipulation fixes the foot
            // at its chosen bed coordinates.
            base = FixedBase{p.x, p.y};
        }
    }

    // =========================================================
    // TEMPORARY GEOMETRY AND COLLISION VALIDATION
    // =========================================================

    g.candidate.emplace(target, base, std::move(profile));

    g.bad = m_supports.check(
        *g.candidate,
        *m_object,
        m_scene,
        id
    ) != Support::Approach::Clear;
}

// =============================================================
// SUPPORT EVENT DISPATCH
// =============================================================

bool Viewport::supportEvent(QEvent* event)
{
    const auto type = event->type();

    const auto id = m_supports.selected();

    const auto stop = [this]
    {
        m_grab.reset();

        m_transformGizmo->setHighlightedAxis(
            std::nullopt
        );

        if (m_supportPreview)
        {
            emit supportPreviewChanged();
        }
        update();
    };

    try
    {
        // =====================================================
        // ACTIVE SUPPORT DRAG
        // =====================================================

        if (m_grab)
        {
            if (
                type == QEvent::MouseMove ||
                type == QEvent::MouseButtonRelease
            )
            {
                auto* e =
                    static_cast<QMouseEvent*>(event);

                if (
                    type == QEvent::MouseMove &&
                    e->buttons() == Qt::LeftButton
                )
                {
                    moveSupport(e->position());

                    return true;
                }

                if (
                    type == QEvent::MouseButtonRelease &&
                    e->button() == Qt::LeftButton
                )
                {
                    // Validate the final cursor position
                    // before recording a single operation.
                    moveSupport(e->position());

                    auto& candidate = m_grab->candidate;
                    bool saved = false;
                    if (candidate && !m_grab->bad && id && !m_supportPreview)
                    {
                        // Direct edits of a committed support keep one undo step.
                        saved = m_history.change(
                            m_supports, std::move(candidate), *m_object, m_scene
                        );
                    }
                    else if (candidate && slicer::render::supportDisplayMesh(
                                 *candidate, *m_object, m_scene))
                    {
                        // A conflict or an explicit preview stays in the editor.
                        // A new insertion always requires Add support.
                        m_supportPreview = std::move(candidate);
                    }

                    stop();

                    if (saved)
                    {
                        emit supportsChanged(false);
                    }

                    return true;
                }

                stop();
            }
            else if (
                type == QEvent::FocusOut ||
                type == QEvent::UngrabMouse ||
                type == QEvent::Wheel ||
                type == QEvent::Resize ||
                type == QEvent::MouseButtonPress ||
                type == QEvent::KeyPress
            )
            {
                // Discard only the drag candidate, preserving the editor draft.
                stop();

                if (type == QEvent::KeyPress)
                {
                    return true;
                }
            }
        }

        if ((!id && !m_supportPreview) || !m_object || m_drag)
        {
            return false;
        }

        // =====================================================
        // KEYBOARD REMOVAL
        // =====================================================

        if (type == QEvent::KeyPress)
        {
            auto* key =
                static_cast<QKeyEvent*>(event);

            if (
                id && key->key() == Qt::Key_Delete &&
                key->modifiers() == Qt::NoModifier
            )
            {
                if (
                    !key->isAutoRepeat() &&
                    m_history.change(
                        m_supports,
                        std::nullopt,
                        *m_object,
                        m_scene
                    )
                )
                {
                    m_supportPreview.reset();
                    stop();

                    emit supportsChanged(false);
                }

                return true;
            }
        }

        // =====================================================
        // CONTROL POINT AND AXIS PICKING
        // =====================================================

        if (
            type != QEvent::MouseButtonPress ||
            !m_referenceBounds ||
            !width() ||
            !height()
        )
        {
            return false;
        }

        auto* e = static_cast<QMouseEvent*>(event);

        if (
            e->buttons() != Qt::LeftButton ||
            e->modifiers() != Qt::NoModifier ||
            !syncSupport()
        )
        {
            return false;
        }

        const auto p = e->position();

        const auto node =
            m_transformGizmo->nodeAt(p);

        auto axis =
            m_transformGizmo->pickTranslationAxis(p);

        // Explicit control points take precedence
        // over overlapping translation arrows.
        if (node)
        {
            m_node = *node;

            axis.reset();
        }
        else if (!axis)
        {
            return false;
        }

        const auto frame =
            slicer::render::prepareSupportFrame(
                *m_referenceBounds,
                m_object.get(),
                m_scene,
                m_supports,
                m_supportPreview,
                id
            );

        const auto matrices =
            slicer::render::prepareSceneMatrices(
                m_camera,
                double(width()) / height(),
                frame.bounds,
                m_object.get()
            );

        setFocus(Qt::MouseFocusReason);

        // Preserve the initial camera projection for
        // the complete drag interaction.
        m_grab = Grab{
            p,
            axis,
            matrices.view,
            matrices.projection
        };

        if (m_supportPreview)
        {
            emit supportPreviewChanged();
        }

        if (axis)
        {
            m_transformGizmo->setHighlightedAxis(
                axis->axis
            );
        }

        update();

        return true;
    }
    catch (const std::exception& e)
    {
        stop();

        qWarning()
            << "Support interaction failed:"
            << e.what();

        return true;
    }

    return false;
}

bool Viewport::event(QEvent* event)
{
    if (supportEvent(event))
    {
        event->accept();

        return true;
    }
    // =========================================================
    // EXPLICIT INTERACTION CANCELLATION
    // =========================================================

    // Process Escape before ordinary keyboard interruptions.
    //
    // The generic interruption handler commits the current
    // preview, whereas an explicit cancellation must recover
    // the previously committed transformation.
    if (
        m_drag &&
        event->type() == QEvent::KeyPress
    )
    {
        auto* keyEvent =
            static_cast<QKeyEvent*>(event);

        // Modifiers alone must never finalize a preview. Escape
        // remains available even while a modifier is held down.
        switch (keyEvent->key())
        {
            case Qt::Key_Shift:
            case Qt::Key_Control:
            case Qt::Key_Alt:
            case Qt::Key_AltGr:
            case Qt::Key_Meta:
                keyEvent->accept();
                return true;

            default:
                break;
        }

        if (keyEvent->key() == Qt::Key_Escape)
        {
            if (!keyEvent->isAutoRepeat())
            {
                cancelObjectDrag();
            }

            keyEvent->accept();

            return true;
        }
    }

    // Clear passive hover feedback when the cursor
    // leaves the viewport or keyboard focus is lost.
    //
    // An active drag keeps its axis highlighted until
    // the interaction is completed or interrupted.
    if (
        !m_drag &&
        m_transformGizmo &&
        (
            event->type() == QEvent::Leave ||
            event->type() == QEvent::FocusOut
        )
    )
    {
        m_transformGizmo->setHighlightedAxis(
            std::nullopt
        );
    }

    if (m_drag)
    {
        // Invalidate the current drag before processing
        // events that may change camera projection,
        // input ownership or object transformation.
        //
        // Preserve the last successfully committed pose.
        switch (event->type())
        {
            case QEvent::MouseButtonPress:
            case QEvent::MouseButtonDblClick:
            case QEvent::FocusOut:
            case QEvent::UngrabMouse:
            case QEvent::Resize:
            case QEvent::Wheel:
            case QEvent::KeyPress:
                endObjectDrag();
                break;

            default:
                break;
        }
    }

    // Preserve the standard Qt event dispatch mechanism.
    return QOpenGLWidget::event(event);
}

void Viewport::mousePressEvent(QMouseEvent* event)
{
    // Reserve an isolated left-button press for object selection.
    // Existing camera controls remain independent.
    if (
        event->button() == Qt::LeftButton &&
        event->buttons() == Qt::LeftButton
    )
    {
        setFocus(Qt::MouseFocusReason);

        if (!m_islands.empty() && m_transformGizmo &&
            (event->modifiers() == Qt::NoModifier || event->modifiers() == Qt::ShiftModifier))
        {
            projectIslands();
            const int marker = m_transformGizmo->islandAt(event->position());
            if (marker >= 0)
            {
                emit islandPicked(marker);
                event->accept();
                return;
            }
        }

        // Shift-click requests a temporary support preview
        // without starting a transformation gesture.
        if (event->modifiers() == Qt::ShiftModifier)
        {
            selectObjectAt(
                event->position(),
                true
            );

            event->accept();

            return;
        }

        // Graphical manipulators take priority over
        // the underlying mesh geometry.
        //
        // A visible arrow may extend beyond the projected
        // silhouette of the selected object.
        if (beginGizmoDrag(event->position()))
        {
            event->accept();

            return;
        }

        // Preserve the existing mesh selection and
        // unrestricted planar translation behavior.
        selectObjectAt(event->position());

        event->accept();

        return;
    }

    handleCameraPress(event);
}

QString Viewport::graphicsError() const
{
    if (!m_graphicsError.isEmpty())
    {
        return m_graphicsError;
    }

    // Qt may fail to create a context before initializeGL()
    // can be called. Detect this condition independently.
    if (!isValid() || !m_functionsReady || !m_gl)
    {
        return QStringLiteral(
            "Unable to initialize OpenGL 3.3 Core."
        );
    }

    if (!m_referenceRenderer || !m_referenceBounds)
    {
        return QStringLiteral(
            "Spatial reference rendering is unavailable."
        );
    }

    if (m_model && !m_renderer)
    {
        return QStringLiteral(
            "The active model could not be restored."
        );
    }

    return {};
}

void Viewport::replaceModel(
    std::unique_ptr<slicer::app::PreparedModel> candidate
)
{
    if (!candidate || !candidate->model || !candidate->object)
    {
        throw std::invalid_argument(
            "Cannot install an incomplete import result."
        );
    }

    if (
        !m_functionsReady ||
        !m_referenceRenderer ||
        !m_referenceBounds ||
        !isValid() ||
        !context() ||
        width() <= 0 ||
        height() <= 0
    )
    {
        throw std::runtime_error(
            "The graphical viewport is not ready."
        );
    }

    const double aspectRatio =
        static_cast<double>(width()) /
        static_cast<double>(height());

    // =========================================================
    // PREPARE CANDIDATE CAMERA
    // =========================================================

    // Copy the current camera to preserve its orientation.
    // Framing modifies only the candidate until all
    // preparation steps have completed successfully.
    auto candidateCamera = m_camera;

    // CPU geometry and surface membership were prepared on the worker.
    // Moving this pointer leaves its borrowed mesh at the same address.
    auto candidateObject = std::move(candidate->object);

    candidateCamera.fitToBounds(
        candidateObject->worldBounds(),
        aspectRatio
    );

    // Validate the candidate model independently of
    // the currently displayed object and its pose.
    validateCameraForRendering(
        candidateCamera,
        candidateObject.get()
    );

    // =========================================================
    // ACTIVATE OPENGL CONTEXT
    // =========================================================

    makeCurrent();

    if (QOpenGLContext::currentContext() != context())
    {
        throw std::runtime_error(
            "Unable to activate the viewport OpenGL context."
        );
    }

    // Release the current context on both successful
    // completion and exception-driven scope exit.
    const auto contextGuard = qScopeGuard(
        [this]()
        {
            doneCurrent();
        }
    );

    // =========================================================
    // PREPARE CANDIDATE RENDERER
    // =========================================================

    // The existing renderer remains alive until the
    // replacement has successfully uploaded its mesh.
    auto candidateRenderer =
        std::make_unique<Renderer>();

    if (!candidateRenderer->initialize(
            *m_gl,
            candidate->upload))
    {
        throw std::runtime_error(
            "Unable to initialize the imported mesh renderer. "
            "See the application log for details."
        );
    }

    // Allocate the shared lifetime token before swapping the current scene.
    std::shared_ptr<const slicer::io::ImportedModel> candidateModel(
        std::move(candidate->model)
    );

    // =========================================================
    // COMMIT MODEL REPLACEMENT
    // =========================================================

    // All potentially failing preparation operations
    // have completed. Transfer ownership without
    // copying the original mesh vertex and face buffers.
    //
    // Assigning the renderer releases the previous GPU
    // resources while the OpenGL context is still current.
    m_renderer = std::move(candidateRenderer);

    // Release the previous object state before replacing
    // the model that owns its referenced mesh.
    //
    // Moving the owner preserves the address of
    // the candidate mesh and its internal containers.
    // Discard interaction state associated with the
    // previous object before committing its replacement.
    endObjectDrag();

    m_object = std::move(candidateObject);

    m_model = std::move(candidateModel);
    m_islands.clear();
    m_islandIndex = -1;

    // Invalidate geometry associated with the previous
    // object only after successful model replacement.
    m_grab.reset();

    m_node = 0;

    m_supports.modelReplaced();

    m_supportPreview.reset();

    // Start a new transformation timeline only after
    // successful replacement of the imported model.
    //
    // Failed imports preserve the previous object and
    // its complete undo/redo history.
    m_history.reset(
        m_object->transform().pose()
    );

    // A successfully imported model starts unselected.
    // Failed imports preserve the previous selection.
    m_objectSelected = false;

    m_camera = candidateCamera;

    m_graphicsError.clear();

    emit graphicsStateChanged();

    // Invalidate drafts only after the replacement has committed.
    emit modelReplaced();

    // Refresh transformation controls after model replacement.
    // The new model starts with its original identity pose.
    emit transformStateChanged();

    qInfo() << "Active model replaced successfully.";

    // Schedule a repaint rather than drawing directly
    // from the file selection event handler.
    update();
}

// =============================================================
// OPENGL INITIALIZATION
// =============================================================

void Viewport::initializeGL()
{
    m_functionsReady = false;
    m_gl = nullptr;

    m_graphicsError.clear();

    // Notify the interface after every initialization attempt,
    // including early returns caused by incompatible contexts.
    const auto notificationGuard = qScopeGuard(
        [this]()
        {
            emit graphicsStateChanged();
        }
    );

    if (
        !context() ||
        QOpenGLContext::currentContext() != context()
    )
    {
        m_graphicsError = QStringLiteral(
            "The viewport OpenGL context is unavailable."
        );

        qCritical().noquote() << m_graphicsError;

        return;
    }

    const QSurfaceFormat actualFormat = context()->format();

    const bool compatibleVersion =
        actualFormat.majorVersion() > 3 ||
        (actualFormat.majorVersion() == 3 &&
         actualFormat.minorVersion() >= 3);

    if (context()->isOpenGLES() ||
        !compatibleVersion ||
        actualFormat.profile() != QSurfaceFormat::CoreProfile)
    {
        m_graphicsError = QStringLiteral(
            "OpenGL 3.3 Core or later is required. "
            "Actual context version: %1.%2."
        ).arg(
            actualFormat.majorVersion()
        ).arg(
            actualFormat.minorVersion()
        );

        qCritical().noquote() << m_graphicsError;

        qCritical() << "Actual context format:" << actualFormat;

        return;
    }

    // Acquire functions owned by the current context instead
    // of retaining an initialized function object across
    // different OpenGL context lifetimes.
    m_gl = QOpenGLVersionFunctionsFactory::get<
        QOpenGLFunctions_3_3_Core
    >(context());

    if (!m_gl)
    {
        m_graphicsError = QStringLiteral(
            "Failed to initialize OpenGL 3.3 Core functions."
        );

        qCritical().noquote() << m_graphicsError;

        return;
    }

    m_functionsReady = true;

    qInfo() << "OpenGL initialized successfully.";

    qInfo() << "OpenGL version:"
            << reinterpret_cast<const char*>(m_gl->glGetString(GL_VERSION));

    qInfo() << "OpenGL vendor:"
            << reinterpret_cast<const char*>(m_gl->glGetString(GL_VENDOR));

    qInfo() << "OpenGL renderer:"
            << reinterpret_cast<const char*>(m_gl->glGetString(GL_RENDERER));

    qInfo() << "GLSL version:"
            << reinterpret_cast<const char*>(
                   m_gl->glGetString(GL_SHADING_LANGUAGE_VERSION));

    qInfo() << "OpenGL profile: Core";

    // Register cleanup for every initialized context.
    // CPU-side model ownership is independent of this
    // graphical resource lifecycle.
    connect(
        context(),
        &QOpenGLContext::aboutToBeDestroyed,
        this,
        &Viewport::cleanupGL,
        Qt::DirectConnection
    );

    try
    {
        // Spatial references remain available independently
        // of imported geometry and configured machine dimensions.
        auto referenceRenderer =
            std::make_unique<PlatformRenderer>();

        if (!referenceRenderer->initialize(*m_gl))
        {
            m_graphicsError = QStringLiteral(
                "Reference renderer initialization failed. "
                "See the application log for details."
            );

            qCritical().noquote() << m_graphicsError;

            return;
        }

        m_referenceRenderer =
            std::move(referenceRenderer);

        // The procedural XY plane has no finite world-space bounds.
        // Retain the world origin as the reference clipping anchor.
        // Machine dimensions must never change automatic framing.
        m_referenceBounds = slicer::geometry::AABB{
            {0.0, 0.0, 0.0},
            {0.0, 0.0, 0.0}
        };
    }
    catch (const std::exception& error)
    {
        m_graphicsError = QStringLiteral(
            "Reference scene preparation failed: %1"
        ).arg(
            QString::fromUtf8(error.what())
        );

        qCritical().noquote() << m_graphicsError;

        return;
    }

    // The initial application scene contains only
    // spatial references. No demonstration mesh is created.
    if (!m_model)
    {
        qInfo() << "Empty scene initialized successfully.";

        return;
    }

    // A retained CPU-side model may need new GPU
    // resources after OpenGL context recreation.
    try
    {
        auto renderer =
            std::make_unique<Renderer>();

        if (!renderer->initialize(
                *m_gl,
                slicer::app::prepareUpload(m_model->imported.mesh)))
        {
            m_graphicsError = QStringLiteral(
                "Unable to restore the active model renderer. "
                "The original mesh remains in memory."
            );

            qCritical().noquote() << m_graphicsError;

            return;
        }

        m_renderer = std::move(renderer);

        // Preserve the existing camera state when
        // reconstructing resources for the same model.
        qInfo() << "Retained model renderer restored.";
    }
    catch (const std::exception& error)
    {
        m_graphicsError = QStringLiteral(
            "Retained model restoration failed: %1"
        ).arg(
            QString::fromUtf8(error.what())
        );

        qCritical().noquote() << m_graphicsError;
    }
}

void Viewport::projectIslands()
{
    if (!m_transformGizmo) return;
    std::vector<QPointF> points;
    if (!m_islands.empty() && m_object)
    {
        const auto view = m_camera.viewMatrix();
        const double f = 0.5 * height() / std::tan(m_camera.verticalFovRadians() / 2);
        points.reserve(m_islands.size());
        for (const auto& marker : m_islands)
        {
            const auto p = slicer::math::transformPoint(view, marker.point);
            QPointF pixel(-100, -100);
            if (p.z < -1e-9)
            {
                const double x = width()*0.5 - f*p.x/p.z;
                const double y = height()*0.5 + f*p.y/p.z;
                if (x >= -10 && y >= -10 && x <= width()+10 && y <= height()+10)
                    pixel = QPointF(x, y);
            }
            points.push_back(pixel);
        }
    }
    m_transformGizmo->setIslands(std::move(points), m_islandIndex);
}

void Viewport::paintGL()
{
    // =========================================================
    // TRANSFORMATION GIZMO SYNCHRONIZATION
    // =========================================================

    // Keep the projected controls synchronized with camera
    // navigation, keyboard transformations, numerical edits
    // and direct mouse manipulation.
    //
    // Only selected, renderable objects expose their
    // transformation controls.
    projectIslands();
    if (m_transformGizmo && !syncSupport())
    {
        const bool gizmoVisible =
            m_functionsReady &&
            m_model &&
            m_object &&
            m_renderer &&
            m_objectSelected;

        m_transformGizmo->synchronize(
            m_camera,
            gizmoVisible
                ? &m_object->transform()
                : nullptr
        );
    }

    if (!m_functionsReady)
    {
        return;
    }

    // Opaque geometry and the Z axis use depth testing.
    // The procedural XY background temporarily disables it.
    m_gl->glEnable(GL_DEPTH_TEST);
    m_gl->glDepthFunc(GL_LESS);
    m_gl->glDepthMask(GL_TRUE);

    // Back-face culling applies to triangular geometry.
    // Independent line primitives are not face-culled.
    m_gl->glEnable(GL_CULL_FACE);
    m_gl->glCullFace(GL_BACK);
    m_gl->glFrontFace(GL_CCW);

    m_gl->glClearColor(
        0.125f,
        0.145f,
        0.180f,
        1.0f
    );

    m_gl->glClearDepth(1.0);
    m_gl->glClearStencil(0);

    // Clear the framebuffer once for the entire scene.
    // Both renderers must retain the same depth buffer.
    m_gl->glClear(
        GL_COLOR_BUFFER_BIT |
        GL_DEPTH_BUFFER_BIT |
        GL_STENCIL_BUFFER_BIT
    );

    if (
        !m_referenceRenderer ||
        !m_referenceBounds ||
        width() <= 0 ||
        height() <= 0
    )
    {
        return;
    }

    try
    {
        const double aspectRatio =
            static_cast<double>(width()) /
            static_cast<double>(height());

        // Include support geometry in the shared clipping
        // interval without changing automatic camera framing.
        const auto supportFrame =
            slicer::render::prepareSupportFrame(
                *m_referenceBounds,
                m_object.get(),
                m_scene,
                m_supports,
                activeSupportPreview(),
                m_supports.selected()
            );

        const auto matrices =
            slicer::render::prepareSceneMatrices(
                m_camera,
                aspectRatio,
                supportFrame.bounds,
                m_object.get()
            );

        // Query the physical OpenGL viewport instead of assuming
        // that Qt logical pixels match framebuffer pixels.
        GLint viewport[4]{};

        m_gl->glGetIntegerv(
            GL_VIEWPORT,
            viewport
        );

        std::optional<slicer::render::PlatformFrame> platform;

        if (viewport[2] > 0 && viewport[3] > 0)
        {
            try
            {
                platform = slicer::render::preparePlatformFrame(
                    m_camera.position(),
                    matrices.view,
                    matrices.projection,
                    m_camera.distance(),
                    viewport[3],
                    m_scene.printVolume()
                );

                // The background never writes depth. Coplanar mesh
                // surfaces retain priority over visual references.
                m_referenceRenderer->drawPlane(
                    *m_gl,
                    *platform
                );
            }
            catch (const std::exception& error)
            {
                platform.reset();

                // A failed visual reference must not prevent
                // an otherwise valid model from being rendered.
                qWarning()
                    << "Platform frame preparation failed:"
                    << error.what();
            }
        }

        // Object transformations affect only mesh uniforms.
        // The original vertex buffer remains unchanged.
        if (m_renderer && matrices.mesh)
        {
            m_renderer->renderMesh(
                *m_gl,
                *matrices.mesh,
                m_objectSelected,
                {}, false, m_cut
            );

            // ================================================
            // MANUAL SUPPORTS AND TEMPORARY PREVIEW
            // ================================================

            for (const auto& draw : supportFrame.draws)
            {
                try
                {
                    // A conflicting draft may coincide exactly with a saved
                    // support or lie inside the model. Draw its full silhouette
                    // without altering the scene depth used by later passes.
                    const bool overlay = draw.invalid && !draw.id;
                    if (overlay)
                    {
                        m_gl->glDepthFunc(GL_ALWAYS);
                        m_gl->glDepthMask(GL_FALSE);
                    }
                    const auto restoreDepth = qScopeGuard([this, overlay]
                    {
                        if (overlay)
                        {
                            m_gl->glDepthMask(GL_TRUE);
                            m_gl->glDepthFunc(GL_LESS);
                        }
                    });
                    m_renderer->renderMesh(
                        *m_gl,
                        matrices.world,
                        draw.selected,
                        draw.mesh,
                        draw.invalid,
                        {},
                        draw.aboveContact
                    );
                }
                catch (const std::exception& error)
                {
                    // A failed support upload must preserve
                    // the remaining visible scene.
                    qWarning()
                        << "Support upload failed:"
                        << error.what();
                }
            }
        }

        // The positive Z axis is a three-dimensional reference.
        // Visible mesh surfaces may occlude it.
        if (platform && platform->zView)
        {
            m_referenceRenderer->drawZ(
                *m_gl,
                *platform->zView,
                matrices.projection
            );
        }
    }
    catch (const std::exception& error)
    {
        qCritical()
            << "Camera matrix preparation failed:"
            << error.what();
    }
}

void Viewport::resizeGL(int width, int height)
{
    if (!m_functionsReady)
    {
        return;
    }

    qInfo() << "Viewport resized:"
            << width << "x" << height
            << "logical pixels";

    // Query the actual attachments of the widget's framebuffer.
    const auto getAttachmentBits =
        [this](GLenum attachment, GLenum sizeParameter)
    {
        GLint attachmentType = GL_NONE;
        GLint bits = 0;

        m_gl->glGetFramebufferAttachmentParameteriv(
            GL_FRAMEBUFFER,
            attachment,
            GL_FRAMEBUFFER_ATTACHMENT_OBJECT_TYPE,
            &attachmentType
        );

        if (attachmentType != GL_NONE)
        {
            m_gl->glGetFramebufferAttachmentParameteriv(
                GL_FRAMEBUFFER,
                attachment,
                sizeParameter,
                &bits
            );
        }

        return bits;
    };

    const GLint depthBits = getAttachmentBits(
        GL_DEPTH_ATTACHMENT,
        GL_FRAMEBUFFER_ATTACHMENT_DEPTH_SIZE
    );

    const GLint stencilBits = getAttachmentBits(
        GL_STENCIL_ATTACHMENT,
        GL_FRAMEBUFFER_ATTACHMENT_STENCIL_SIZE
    );

    qInfo() << "Depth buffer bits:" << depthBits;
    qInfo() << "Stencil buffer bits:" << stencilBits;

    if (depthBits < 24 || stencilBits < 8)
    {
        qWarning() << "Framebuffer has fewer bits than requested.";
    }
}

// =============================================================
// CAMERA MOUSE INTERACTION
// =============================================================

void Viewport::handleCameraPress(
    QMouseEvent* event
)
{
    if (
        m_functionsReady &&
        m_referenceRenderer &&
        (
            event->button() == Qt::RightButton ||
            event->button() == Qt::MiddleButton
        )
    )
    {
        // Start each drag from the current position
        // to prevent jumps caused by stale coordinates.
        m_lastMousePosition = event->position();

        setFocus(Qt::MouseFocusReason);

        event->accept();

        return;
    }

    QOpenGLWidget::mousePressEvent(event);
}

// =============================================================
// PLANAR OBJECT TRANSLATION
// =============================================================

void Viewport::dragObjectTo(const QPointF& position)
{
    if (
        !m_drag ||
        !isObjectSelected() ||
        width() <= 0 ||
        height() <= 0
    )
    {
        return;
    }

    auto& drag = *m_drag;

    // =========================================================
    // DRAG ACTIVATION
    // =========================================================

    // Respect the platform-specific drag threshold.
    // Small cursor movements during selection must not
    // accidentally modify the object transformation.
    if (!drag.active)
    {
        const auto delta = position - drag.press;

        if (
            delta.manhattanLength() <
            QApplication::startDragDistance()
        )
        {
            return;
        }

        drag.active = true;
    }

    // Ignore positions outside the logical viewport.
    // Preserve the last successfully validated pose.
    if (
        position.x() < 0.0 ||
        position.y() < 0.0 ||
        position.x() >= width() ||
        position.y() >= height()
    )
    {
        return;
    }

    try
    {
        // =====================================================
        // EXACT TRANSLATION RESTORATION
        // =====================================================

        // Returning the cursor to the original press position
        // must restore the original translation exactly.
        //
        // Avoid reconstructing the same coordinates through
        // repeated projection and intersection calculations.
        //
        // Rotation retains its independent angular tracking
        // to support multiple complete revolutions.
        if (
            !drag.rotation &&
            position.x() == drag.press.x() &&
            position.y() == drag.press.y()
        )
        {
            const auto current =
                m_object->transform().pose();

            if (
                current.translation.x != drag.translation.x ||
                current.translation.y != drag.translation.y ||
                current.translation.z != drag.translation.z
            )
            {
                auto restored = current;

                restored.translation =
                    drag.translation;

                setObjectPose(restored);
            }

            return;
        }

        // =====================================================
        // CONSTRAINED AXIAL TRANSLATION
        // =====================================================

        if (drag.axis)
        {
            dragAlongAxis(position);

            return;
        }

        // =====================================================
        // CONSTRAINED AXIAL ROTATION
        // =====================================================

        if (drag.rotation)
        {
            dragAroundAxis(position);

            return;
        }

        // =====================================================
        // SCREEN-TO-WORLD UNPROJECTION
        // =====================================================

        const double ndcX =
            2.0 * position.x() /
            static_cast<double>(width()) - 1.0;

        const double ndcY =
            1.0 - 2.0 * position.y() /
            static_cast<double>(height());

        const auto ray =
            slicer::geometry::makePickRay(
                ndcX,
                ndcY,
                drag.view,
                drag.projection
            );

        // =====================================================
        // RAY-PLANE INTERSECTION
        // =====================================================

        // The horizontal interaction plane passes through
        // the original world-space contact point.
        //
        // Ray:
        //     P(t) = O + tD
        //
        // Plane:
        //     P.z = anchor.z
        //
        // Intersection:
        //     t = (anchor.z - O.z) / D.z

        if (std::abs(ray.direction.z) < MIN_DRAG_Z)
        {
            return;
        }

        const double t =
            (drag.anchor.z - ray.origin.z) /
            ray.direction.z;

        // Reject invalid or invisible intersections.
        if (
            !std::isfinite(t) ||
            t < 0.0 ||
            t >= ray.maxDistance
        )
        {
            return;
        }

        const auto point = slicer::math::add(
            ray.origin,
            slicer::math::scale(
                ray.direction,
                t
            )
        );

        // =====================================================
        // ABSOLUTE TRANSLATION UPDATE
        // =====================================================

        // Compute displacement relative to the original
        // contact point instead of accumulating successive
        // mouse movements.
        //
        // This avoids cumulative numerical drift.

        auto pose = m_object->transform().pose();

        const auto previous = pose.translation;

        pose.translation.x =
            drag.translation.x +
            (point.x - drag.anchor.x);

        pose.translation.y =
            drag.translation.y +
            (point.y - drag.anchor.y);

        // Preserve Z translation, orientation and scale.
        //
        // Reuse the existing transactional validation path
        // and avoid redundant updates on mouse release.
        if (
            pose.translation.x != previous.x ||
            pose.translation.y != previous.y
        )
        {
            setObjectPose(pose);
        }
    }
    catch (const std::exception& error)
    {
        // Terminate invalid interactions without replacing
        // the last successfully validated transformation.
        endObjectDrag();

        qWarning() << "Object drag rejected:"
                   << error.what();
    }
}

// =============================================================
// MOUSE MOVEMENT DISPATCH
// =============================================================

void Viewport::mouseMoveEvent(
    QMouseEvent* event
)
{
    // =========================================================
    // PASSIVE TRANSLATION AXIS HOVER
    // =========================================================

    if (
        !m_drag &&
        m_transformGizmo &&
        event->buttons() == Qt::NoButton
    )
    {
        if (isObjectSelected() || m_supports.selected() || m_supportPreview)
        {
            m_transformGizmo->updateHover(
                event->position()
            );
        }
        else
        {
            m_transformGizmo->setHighlightedAxis(
                std::nullopt
            );
        }
    }

    // Camera navigation must not retain an unrelated
    // translation-axis hover highlight.
    if (
        !m_drag &&
        m_transformGizmo &&
        event->buttons() != Qt::NoButton
    )
    {
        m_transformGizmo->setHighlightedAxis(
            std::nullopt
        );
    }

    // Reserve isolated left-button dragging for object
    // translation, preserving existing camera controls.
    if (
        m_drag &&
        event->buttons() == Qt::LeftButton
    )
    {
        dragObjectTo(event->position());

        event->accept();

        return;
    }

    const bool orbitActive =
        event->buttons().testFlag(
            Qt::RightButton
        );

    const bool panActive =
        event->buttons().testFlag(
            Qt::MiddleButton
        );

    if (
        !m_functionsReady ||
        !m_referenceRenderer ||
        (!orbitActive && !panActive)
    )
    {
        QOpenGLWidget::mouseMoveEvent(event);

        return;
    }

    const QPointF currentPosition =
        event->position();

    const QPointF displacement =
        currentPosition - m_lastMousePosition;

    // Advance the reference position even if the
    // camera update is rejected, preventing accumulated
    // displacement from affecting later mouse events.
    m_lastMousePosition = currentPosition;

    if (
        displacement.x() == 0.0 &&
        displacement.y() == 0.0
    )
    {
        event->accept();

        return;
    }

    try
    {
        // Preserve the previous camera if the candidate
        // cannot produce a valid graphical transformation.
        auto candidateCamera = m_camera;

        if (orbitActive)
        {
            // Convert screen displacement to radians.
            // Negate horizontal movement so dragging
            // right decreases the camera azimuth.
            // Screen Y increases downwards, so dragging
            // upwards increases camera elevation.
            const double deltaAzimuth =
                -displacement.x() *
                ORBIT_SENSITIVITY;

            const double deltaElevation =
                -displacement.y() *
                ORBIT_SENSITIVITY;

            candidateCamera.orbit(
                deltaAzimuth,
                deltaElevation
            );
        }
        else if (panActive && height() > 0)
        {
            // Both mouse displacement and viewport
            // height are expressed in logical pixels.
            candidateCamera.pan(
                displacement.x(),
                displacement.y(),
                static_cast<double>(height())
            );
        }

        // Commit the candidate only after validating
        // its extended projection and GPU representation.
        validateCameraForRendering(
            candidateCamera,
            m_object.get()
        );

        m_camera = candidateCamera;

        // Request a repaint through Qt rather than
        // issuing OpenGL commands from an input event.
        update();
    }
    catch (const std::exception& error)
    {
        qWarning() << "Camera drag rejected:"
                   << error.what();
    }

    event->accept();
}

void Viewport::mouseReleaseEvent(
    QMouseEvent* event
)
{
    // Commit the final cursor position before releasing
    // the temporary interaction state.
    //
    // The object remains selected after dragging.
    if (event->button() == Qt::LeftButton)
    {
        if (m_drag)
        {
            dragObjectTo(event->position());

            endObjectDrag();
        }

        event->accept();

        return;
    }

    if (
        m_functionsReady &&
        m_referenceRenderer &&
        (
            event->button() == Qt::RightButton ||
            event->button() == Qt::MiddleButton
        )
    )
    {
        // Keep the position synchronized when switching
        // between overlapping mouse button interactions.
        m_lastMousePosition = event->position();

        event->accept();

        return;
    }

    QOpenGLWidget::mouseReleaseEvent(event);
}

// =============================================================
// CAMERA ZOOM
// =============================================================

void Viewport::wheelEvent(
    QWheelEvent* event
)
{
    if (!m_functionsReady || !m_referenceRenderer)
    {
        QOpenGLWidget::wheelEvent(event);

        return;
    }

    const int angleDelta =
        event->angleDelta().y();

    double wheelSteps = 0.0;

    if (angleDelta != 0)
    {
        // Preserve fractional steps from high-resolution
        // mouse wheels instead of using integer division.
        wheelSteps =
            static_cast<double>(angleDelta) /
            WHEEL_UNITS_PER_STEP;
    }
    else
    {
        // Some scrolling devices report pixel deltas
        // without corresponding angle deltas.
        wheelSteps =
            static_cast<double>(
                event->pixelDelta().y()
            ) / SCROLL_PIXELS_PER_STEP;
    }

    if (wheelSteps == 0.0)
    {
        QOpenGLWidget::wheelEvent(event);

        return;
    }

    try
    {
        // Apply zoom transactionally to preserve the
        // current graphical camera on validation failure.
        auto candidateCamera = m_camera;

        candidateCamera.zoom(wheelSteps);

        validateCameraForRendering(
            candidateCamera,
            m_object.get()
        );

        m_camera = candidateCamera;

        update();
    }
    catch (const std::exception& error)
    {
        qWarning() << "Camera zoom rejected:"
                   << error.what();
    }

    event->accept();
}

// =============================================================
// CAMERA AND OBJECT KEYBOARD INTERACTION
// =============================================================

bool Viewport::handleHistoryKey(
    const QKeyEvent& event
)
{
    if (
        !hasFocus() ||
        !m_object
    )
    {
        return false;
    }

    // =========================================================
    // HISTORY SHORTCUT RECOGNITION
    // =========================================================

    const auto modifiers = event.modifiers();

    const bool ctrl =
        modifiers == Qt::ControlModifier;

    const bool ctrlShift =
        modifiers ==
        (Qt::ControlModifier | Qt::ShiftModifier);

    const bool undo =
        ctrl && event.key() == Qt::Key_Z;

    const bool redo =
        (ctrl && event.key() == Qt::Key_Y) ||
        (ctrlShift && event.key() == Qt::Key_Z);

    if (!undo && !redo)
    {
        return false;
    }

    // Prevent a held shortcut from unexpectedly consuming
    // several transformation history entries.
    if (event.isAutoRepeat())
    {
        return true;
    }

    // =========================================================
    // TRANSACTIONAL HISTORY RESTORATION
    // =========================================================

    using Direction =
        slicer::scene::PoseHistory::Direction;

    try
    {
        const bool restored = m_history.restore(
            undo
                ? Direction::Undo
                : Direction::Redo,

            [this](
                const slicer::scene::Transform::Pose& pose
            )
            {
                // Restore the candidate through the same
                // geometric and graphical validation path
                // used by ordinary transformations.
                installPose(pose);

                m_supports.select(std::nullopt);

                m_objectSelected = true;
            },
            &m_supports
        );

        if (restored)
        {
            m_supportPreview.reset();

            m_node = 0;

            emit supportsChanged(false);
            // Notify observers only after both the object
            // transformation and history cursor have been
            // committed successfully.
            emit transformStateChanged();

            update();
        }
    }
    catch (const std::exception& error)
    {
        // Preserve the existing pose and history cursor
        // whenever restoration validation fails.
        qWarning()
            << "History restore rejected:"
            << error.what();
    }

    return true;
}

// =============================================================
// KEYBOARD EVENT DISPATCH
// =============================================================

void Viewport::keyPressEvent(
    QKeyEvent* event
)
{
    // Cancel the temporary support without modifying
    // the collection or object transformation history.
    if (event->key() == Qt::Key_Escape)
    {
        emit supportCancelled();

        event->accept();

        return;
    }

    // History commands take priority over ordinary object
    // manipulation and camera keyboard controls.
    if (handleHistoryKey(*event))
    {
        event->accept();

        return;
    }

    if (
        event->key() == Qt::Key_F &&
        event->modifiers() == Qt::NoModifier
    )
    {
        // Framing is an explicit command rather than
        // a continuous action driven by key repetition.
        if (!event->isAutoRepeat())
        {
            fitScene();
        }

        event->accept();

        return;
    }

    if (handleObjectKey(*event))
    {
        event->accept();
        return;
    }

    QOpenGLWidget::keyPressEvent(event);
}

bool Viewport::handleObjectKey(const QKeyEvent& event)
{
    if (!hasFocus() || !isObjectSelected())
    {
        return false;
    }

    const auto modifiers = event.modifiers();

    if (modifiers != Qt::NoModifier &&
        modifiers != Qt::ShiftModifier)
    {
        return false;
    }

    slicer::math::Vector3 axis{};

    switch (event.key())
    {
        case Qt::Key_Left:     axis.x = -1.0; break;
        case Qt::Key_Right:    axis.x =  1.0; break;
        case Qt::Key_Down:     axis.y = -1.0; break;
        case Qt::Key_Up:       axis.y =  1.0; break;
        case Qt::Key_PageDown: axis.z = -1.0; break;
        case Qt::Key_PageUp:   axis.z =  1.0; break;
        default: return false;
    }

    constexpr double stepMm = 1.0;
    constexpr double stepRad = 5.0 * std::numbers::pi / 180.0;

    try
    {
        auto candidate = m_object->transform();

        if (modifiers == Qt::ShiftModifier)
        {
            candidate.rotateWorld(
                slicer::math::Quaternion::fromAxisAngle(axis, stepRad)
            );
        }
        else
        {
            candidate.translateWorld(
                slicer::math::scale(axis, stepMm)
            );
        }

        setObjectPose(candidate.pose());
    }
    catch (const std::exception& error)
    {
        qWarning() << "Object step rejected:" << error.what();
    }

    return true;
}

// =============================================================
// AUTOMATIC SCENE FRAMING
// =============================================================

void Viewport::validateCameraForRendering(
    const slicer::camera::OrbitCamera& camera,
    const slicer::scene::ObjectState* object
) const
{
    if (
        !m_referenceBounds ||
        width() <= 0 ||
        height() <= 0
    )
    {
        throw std::runtime_error(
            "Viewport projection is unavailable."
        );
    }

    const double aspectRatio =
        static_cast<double>(width()) /
        static_cast<double>(height());

    // Reuse the complete rendering preparation path.
    // No OpenGL context or GPU allocation is required.
    (void)slicer::render::prepareSceneMatrices(
        camera,
        aspectRatio,
        *m_referenceBounds,
        object
    );
}

void Viewport::fitScene()
{
    if (
        !m_functionsReady ||
        !m_object ||
        !m_renderer ||
        !m_referenceBounds ||
        width() <= 0 ||
        height() <= 0
    )
    {
        return;
    }

    try
    {
        const double aspectRatio =
            static_cast<double>(width()) /
            static_cast<double>(height());

        // Prepare the framing operation independently
        // to preserve the previous camera if extended
        // clipping or GPU matrix validation fails.
        auto candidateCamera = m_camera;

        candidateCamera.fitToBounds(
            m_object->worldBounds(),
            aspectRatio
        );

        validateCameraForRendering(
            candidateCamera,
            m_object.get()
        );

        // Commit only the successfully validated camera.
        m_camera = candidateCamera;

        update();
    }
    catch (const std::exception& error)
    {
        qWarning()
            << "Camera framing rejected:"
            << error.what();
    }
}

void Viewport::cleanupGL()
{
    m_functionsReady = false;

    auto* currentViewportContext = context();

    if (m_renderer || m_referenceRenderer)
    {
        bool contextActivated = false;

        if (currentViewportContext)
        {
            makeCurrent();

            contextActivated =
                QOpenGLContext::currentContext() ==
                currentViewportContext;
        }

        if (!contextActivated)
        {
            // Normal cleanup requires a current context.
            // Context loss may prevent explicit resource
            // release; Qt must then handle its resource
            // wrappers according to the context lifecycle.
            qWarning()
                << "OpenGL context unavailable during cleanup.";
        }

        // Release graphical resource ownership before
        // releasing a successfully activated context.
        m_referenceRenderer.reset();

        m_renderer.reset();

        if (contextActivated)
        {
            doneCurrent();
        }

        qInfo() << "Renderer resources released.";

        qInfo() << "Reference renderer resources released.";
    }

    // These bounds describe the generated graphical
    // reference resources and are rebuilt on initialization.
    m_referenceBounds.reset();

    // The functions object is owned by the OpenGL context.
    // Never reuse its pointer after graphical cleanup.
    m_gl = nullptr;

    emit graphicsStateChanged();

    // Preserve m_model and m_camera so an existing
    // scene can survive OpenGL context recreation.
    //
    // CPU-side model ownership is released naturally
    // when the viewport itself is destroyed.

    if (currentViewportContext)
    {
        disconnect(
            currentViewportContext,
            &QOpenGLContext::aboutToBeDestroyed,
            this,
            &Viewport::cleanupGL
        );
    }
}