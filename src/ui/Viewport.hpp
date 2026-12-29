#pragma once

#include <QOpenGLWidget>
#include <QOpenGLFunctions_3_3_Core>
#include <QPointF>
#include <QString>

#include <memory>
#include <optional>

#include "app/ModelImport.hpp"
#include "camera/OrbitCamera.hpp"
#include "geometry/MeshGeometry.hpp"
#include "io/ImportedModel.hpp"
#include "scene/ObjectState.hpp"
#include "scene/Placement.hpp"
#include "scene/PoseHistory.hpp"
#include "scene/SceneState.hpp"
#include "scene/SupportCollection.hpp"
#include "slicing/SliceScene.hpp"
#include "TransformGizmo.hpp"

class Renderer;
class PlatformRenderer;
class QMouseEvent;
class QWheelEvent;
class QKeyEvent;

/**
 * @brief Provides an interactive OpenGL rendering area
 *        for the application.
 *
 * Manages the graphical context lifecycle, camera state
 * and user interaction with the rendered scene.
 *
 * Owns the active imported model independently of
 * its graphical representation and OpenGL resources.
 *
 * Coordinates mesh rendering and independent spatial
 * reference rendering using a shared camera projection.
 *
 * Supports transactional model replacement and
 * automatic framing of successfully imported geometry.
 *
 * Mathematical and geometric operations remain
 * independent of Qt and OpenGL.
 */
class Viewport : public QOpenGLWidget
{
    Q_OBJECT

public:
    /**
     * @brief Constructs the graphical viewport.
     * @param parent Optional parent widget responsible
     *        for ownership.
     */
    explicit Viewport(QWidget* parent = nullptr);

    /**
     * @brief Releases graphical resources and the active model.
     */
    ~Viewport() override;

    /**
     * @brief Replaces the active model transactionally.
     *
     * @param candidate CPU-prepared model, state and graphics data whose
     *        ownership is transferred to the viewport.
     *
     * Prepares a candidate camera and renderer before
     * replacing any existing scene resources.
     *
     * Automatically frames the imported mesh while
     * preserving the current orbital orientation.
     *
     * The original model, renderer and camera state
     * remain unchanged if candidate preparation fails.
     *
     * Reference grid resources are not reconstructed.
     *
     * @pre Must be called on the graphical interface
     *      thread, outside an active rendering callback.
     * @pre The model, state and buffer come from the same import task.
     *
     * @throws std::invalid_argument if candidate is null.
     * @throws std::runtime_error if graphical resources
     *         are unavailable or renderer initialization fails.
     *
     * Numerical, allocation and camera validation
     * exceptions may propagate to the caller.
     */
    void replaceModel(
        std::unique_ptr<slicer::app::PreparedModel> candidate
    );

    /**
     * @brief Provides read-only access to the active model.
     *
     * @return Pointer to the current imported model,
     *         or nullptr if no model has been loaded.
     *
     * Ownership remains with the viewport.
     *
     * The returned pointer is invalidated by successful
     * model replacement or viewport destruction.
     */
    const slicer::io::ImportedModel* activeModel() const noexcept;

    /**
     * @brief Provides read-only access to the session state.
     *
     * @return Reference to the state owned by this viewport.
     *
     * The session survives object replacement, deselection,
     * pose restoration and OpenGL context recreation.
     *
     * The returned reference remains valid for the lifetime
     * of the viewport.
     *
     * Time complexity: O(1).
     */
    [[nodiscard]] const slicer::scene::SceneState&
    sceneState() const noexcept
    {
        return m_scene;
    }

    /**
     * @brief Applies a complete set of print volume dimensions.
     *
     * @param dimensions Full X and Y spans and maximum Z
     *        height in millimeters.
     *
     * @pre Must be called on the graphical interface thread.
     *
     * @throws std::invalid_argument If the dimensions are
     *         non-positive, non-finite or have unsupported
     *         horizontal half extents.
     *
     * Rejected input preserves the previous session limits.
     * The camera, object pose and transformation history
     * remain unchanged.
     */
    void applyPrintVolume(
        slicer::math::Vector3 dimensions
    );

    /**
     * @brief Removes the configured session limits.
     *
     * Preserves the active model, camera and pose history.
     * Repeated calls are safe.
     *
     * @pre Must be called on the graphical interface thread.
     */
    void clearPrintVolume();

    /**
     * @brief Notifies observers after applying or clearing
     *        the session print volume.
     *
     * Receivers must retrieve the current validated state
     * through sceneState().
     */
    Q_SIGNAL void printVolumeChanged();

    /** @brief A surface target was picked for a new support. */
    Q_SIGNAL void supportPicked(
        const slicer::scene::SupportAnchor& anchor
    );

    /**
     * @brief Discards pending support input without
     *        modifying committed items.
     */
    Q_SIGNAL void supportCancelled();

    /** @brief Synchronizes a pending support edit without changing history. */
    Q_SIGNAL void supportPreviewChanged();

    /** @brief Select one detected contact without inserting a support. */
    Q_SIGNAL void islandPicked(int index);

    /**
     * @brief Refreshes the support editor after
     *        selection, editing or history restoration.
     *
     * @param openTab True when direct selection should
     *        activate the support editor.
     */
    Q_SIGNAL void supportsChanged(bool openTab);

    /**
     * @brief Checks whether the active object is selected.
     *
     * @return True when an imported object exists and
     *         is currently selected.
     *
     * Independent of camera navigation and GPU resources.
     *
     * Time complexity: O(1).
     */
    bool isObjectSelected() const noexcept
    {
        return m_object && m_objectSelected;
    }

    /**
     * @brief Returns the current pose of the selected object.
     *
     * @return Independent copy of the validated pose,
     *         or std::nullopt when no object is selected.
     *
     * The returned pose contains no mesh buffers or
     * references to graphical resources.
     *
     * Time complexity: O(1).
     * Auxiliary space complexity: O(1).
     */
    std::optional<slicer::scene::Transform::Pose>
    selectedPose() const noexcept
    {
        if (!isObjectSelected())
        {
            return std::nullopt;
        }

        return m_object->transform().pose();
    }

    /** @brief Returns the active surface bounds even when deselected. */
    [[nodiscard]] std::optional<slicer::geometry::AABB> surfaceBounds() const noexcept
    {
        return m_object ? m_object->surfaceBounds() : std::nullopt;
    }

    /**
     * @brief Notifies graphical controls of spatial state changes.
     *
     * Emitted after successful pose updates, selection changes
     * and transactional model replacement.
     *
     * Receivers must retrieve the current validated state
     * through the public viewport interface.
     */
    Q_SIGNAL void transformStateChanged();

    /** @brief Invalidates per-model drafts after a successful replacement. */
    Q_SIGNAL void modelReplaced();

    /**
     * @brief Applies an absolute pose to the active object.
     *
     * @param pose Candidate translation, rotation and scaling.
     *
     * Validates the candidate transformation, world bounds,
     * camera clipping interval and GPU matrix representation
     * before replacing the active spatial state.
     *
     * The original mesh and existing GPU buffers are preserved.
     *
     * Requests a repaint after successful validation.
     *
     * @throws std::logic_error if no active object exists.
     * @throws std::runtime_error if projection is unavailable.
     *
     * Numerical and allocation exceptions may propagate.
     *
     * A rejected pose preserves the previous object state.
     *
     * Time complexity:
     * - O(1) for pure translations.
     * - O(V) for changes to rotation or scale.
     *
     * Auxiliary space complexity: O(1).
     */
    void setObjectPose(
        const slicer::scene::Transform::Pose& pose
    );

    /**
     * @brief Applies a geometric placement operation
     *        to the selected object.
     *
     * @param action Requested world-space alignment.
     *
     * Supported operations include horizontal centering
     * and vertical placement on the printing plane.
     *
     * Preserves the original mesh, rotation, local pivot
     * and scale factors.
     *
     * A successful operation synchronizes the numerical
     * controls and graphical transformation gizmo.
     *
     * @throws std::logic_error If no selected renderable
     *         object is available.
     *
     * Geometric and numerical validation exceptions
     * propagate without replacing the previous pose.
     *
     * Time complexity: O(F).
     * Auxiliary space complexity: O(1).
     */
    void placeSelectedObject(
        slicer::scene::Placement action
    );

    /**
     * @brief Reports the current graphical initialization error.
     *
     * @return Empty string when the graphical scene is ready,
     *         or a diagnostic describing its unavailable resources.
     */
    QString graphicsError() const;

signals:
    /**
     * @brief Notifies the interface of graphical state changes.
     *
     * Receivers should query graphicsError() after delivery
     * rather than retain a potentially outdated error message.
     */
    void graphicsStateChanged();

protected:
    /**
     * @brief Initializes OpenGL functions and rendering resources.
     *
     * Called by Qt when the OpenGL context is current.
     */
    void initializeGL() override;

    /**
     * @brief Renders the current frame using the camera state.
     *
     * Called with the widget's OpenGL framebuffer bound.
     */
    void paintGL() override;

    /**
     * @brief Handles changes to the viewport dimensions.
     * @param width Widget width in logical pixels.
     * @param height Widget height in logical pixels.
     */
    void resizeGL(int width, int height) override;

    /**
     * @brief Initializes object selection or camera interaction.
     *
     * An isolated left-button press performs mesh picking
     * and prepares a possible planar object translation.
     *
     * @param event Mouse button press event.
     *
     * Right-button dragging controls orbital rotation.
     * Middle-button dragging controls camera translation.
     */
    void mousePressEvent(QMouseEvent* event) override;

    /**
     * @brief Updates object translation or camera navigation.
     *
     * Left-button dragging supports planar translation,
     * constrained translation and constrained rotation
     * through the graphical transformation gizmo.
     *
     * @param event Mouse movement event.
     *
     * Uses logical pixel coordinates.
     * Orbital rotation takes priority when both camera
     * control buttons are pressed.
     */
    void mouseMoveEvent(QMouseEvent* event) override;

    /**
     * @brief Completes an object or camera drag interaction.
     *
     * Releases temporary interaction state while preserving
     * the last successfully validated object transformation.
     * @param event Mouse button release event.
     */
    void mouseReleaseEvent(QMouseEvent* event) override;

    /**
     * @brief Adjusts the orbital distance using wheel input.
     *
     * @param event Mouse wheel or compatible scrolling event.
     *
     * Supports fractional wheel steps.
     */
    void wheelEvent(QWheelEvent* event) override;

    /**
     * @brief Frames the scene or steps the selected object.
     * @param event Keyboard press event.
     */
    void keyPressEvent(QKeyEvent* event) override;

private:
    /**
     * @brief Applies a world-space step of 1 mm or 5 degrees.
     * @return True if the viewport handled the key.
     */
    bool handleObjectKey(const QKeyEvent& event);

    // =========================================================
    // TRANSFORMATION HISTORY
    // =========================================================

    // Stores validated transformation states independently
    // of mesh geometry and OpenGL resources.
    slicer::scene::PoseHistory m_history;

    /**
     * @brief Validates and installs a candidate pose.
     *
     * @param pose Candidate spatial transformation.
     *
     * Performs transactional object and camera validation
     * without recording history or notifying observers.
     *
     * Shared by normal editing and history restoration.
     *
     * Validation failures preserve the active object state.
     */
    void installPose(
        const slicer::scene::Transform::Pose& pose
    );

    /**
     * @brief Processes object transformation history shortcuts.
     *
     * @param event Keyboard event received by the viewport.
     * @return True when a history command was recognized.
     *
     * Supports Ctrl+Z, Ctrl+Y and Ctrl+Shift+Z.
     *
     * Text editors retain their native keyboard behavior
     * while owning keyboard focus.
     */
    bool handleHistoryKey(const QKeyEvent& event);

    /**
     * @brief Releases renderer resources with the context current.
     */
    void cleanupGL();

    /**
     * @brief Frames the current scene using its cached bounds.
     *
     * Preserves the current orbital orientation.
     * Requests a new frame after a successful update.
     *
     * Does nothing when scene bounds or valid viewport
     * dimensions are unavailable.
     */
    void fitScene();

    /**
     * @brief Processes the existing camera mouse controls.
     *
     * @param event Original mouse press event.
     *
     * Preserves the established orbital navigation
     * and camera panning behavior.
     */
    void handleCameraPress(QMouseEvent* event);

    /**
     * @brief Selects the mesh or replaces the temporary
     *        support preview.
     *
     * @param position Cursor in Qt logical pixels.
     * @param preview True for a noncommitting support click.
     *
     * A preview never initiates a drag or changes
     * the pose history.
     */
    void selectObjectAt(
        const QPointF& position,
        bool preview = false
    );

    /**
     * @brief Temporary state of an object manipulation.
     *
     * Supports unrestricted XY translation, constrained
     * world-axis translation and world-axis rotation.
     *
     * Preserves the original contact point and translation
     * throughout the interaction.
     *
     * Camera matrices are captured at mouse press to keep
     * the screen-to-world mapping consistent.
     *
     * No mesh geometry or GPU resources are copied.
     */
    struct ObjectDrag
    {
        QPointF press;

        slicer::math::Vector3 anchor;

        slicer::math::Vector3 translation;

        slicer::math::Matrix4 view;

        slicer::math::Matrix4 projection;

        bool active = false;

        // An engaged axis constrains translation to one
        // world direction. Otherwise, planar XY dragging
        // remains active.
        std::optional<TransformGizmo::AxisDrag> axis{};

        // Rotation and axial translation are mutually
        // exclusive interaction modes.
        std::optional<TransformGizmo::RotationDrag> rotation{};

        // Preserve the original orientation throughout
        // the drag to avoid incremental quaternion drift.
        slicer::math::Quaternion initialRotation{};
    };

    // A disengaged optional represents an idle interaction.
    std::optional<ObjectDrag> m_drag;

    // Transparent transformation overlay.
    //
    // Ownership belongs to the Qt parent-child hierarchy.
    // The overlay stores no persistent mesh references and
    // remains independent of OpenGL resource recreation.
    TransformGizmo* m_transformGizmo = nullptr;

    /**
     * @brief Dispatches the active object manipulation.
     *
     * Selects planar translation, axial translation or
     * axial rotation according to the initial mouse press.
     *
     * @param position Cursor position in logical pixels.
     *
     * Preserves all transformation components that are
     * unrelated to the active manipulation mode.
     *
     * Invalid intersections preserve the last valid pose.
     * No additional mesh intersection search is required.
     */
    void dragObjectTo(const QPointF& position);

    /**
     * @brief Attempts to initialize a gizmo interaction.
     *
     * @param position Initial cursor position.
     * @return True when an interactive control was selected.
     *
     * Picking priority:
     * 1. Translation arrows.
     * 2. Rotation rings.
     * 3. Underlying mesh geometry.
     */
    bool beginGizmoDrag(const QPointF& position);

    /**
     * @brief Applies a world-axis translation.
     *
     * @param position Current cursor position.
     *
     * Preserves the original orientation, scale and
     * translation components of the unconstrained axes.
     */
    void dragAlongAxis(const QPointF& position);

    /**
     * @brief Rotates the selected object around a world axis.
     *
     * @param position Current cursor position in logical pixels.
     *
     * Reconstructs continuous angular displacement from the
     * projected rotation ring and applies it to the original
     * quaternion captured at mouse press.
     *
     * Preserves world translation, local scale and pivot.
     *
     * Numerical validation failures preserve the previous
     * successfully committed transformation.
     */
    void dragAroundAxis(const QPointF& position);

    /**
     * @brief Releases temporary object interaction state.
     *
     * Preserves the last validated transformation and
     * clears the highlighted translation axis.
     */
    void endObjectDrag();

    /**
     * @brief Cancels an active object manipulation.
     *
     * Restores the last committed transformation without
     * creating a new history entry or discarding the
     * currently available redo branch.
     *
     * Applies to planar translation, constrained translation
     * and world-axis rotation.
     *
     * If restoration fails numerical validation, the last
     * valid preview is preserved as an undoable operation.
     */
    void cancelObjectDrag();

    /**
     * @brief Handles interruptions of an object drag.
     *
     * @param event Incoming Qt event.
     * @return Result of the underlying widget event handler.
     *
     * Invalidates temporary interaction state whenever
     * the original interaction context becomes unreliable.
     */
    bool event(QEvent* event) override;

    /**
     * @brief Validates a candidate camera and object state.
     *
     * @param camera Candidate orbital camera.
     * @param object Active or candidate spatial state,
     *        or nullptr for an empty scene.
     *
     * Uses the same matrix preparation and clipping
     * calculations as the rendering path.
     *
     * Does not modify scene state or GPU resources.
     *
     * @throws std::runtime_error if viewport dimensions
     *         or reference bounds are unavailable.
     *
     * Numerical validation exceptions may propagate.
     */
    void validateCameraForRendering(
        const slicer::camera::OrbitCamera& camera,
        const slicer::scene::ObjectState* object
    ) const;

    // Session settings remain independent of imported model
    // ownership, pose history and graphical resources.
    slicer::scene::SceneState m_scene;

    // Persistent manual support definitions.
    // CPU geometry remains independent of the OpenGL context.
    friend class SupportPanel;
    friend class StackPanel;

    // =========================================================
    // SUPPORT MANIPULATION
    // =========================================================

    struct Grab
    {
        QPointF press;

        std::optional<TransformGizmo::AxisDrag> axis;

        slicer::math::Matrix4 view;
        slicer::math::Matrix4 projection;

        bool bad = false;
        std::optional<slicer::scene::Support> candidate{};
    };

    std::optional<Grab> m_grab;

    /// During a drag the editor's original draft remains the rollback point.
    const std::optional<slicer::scene::Support>& activeSupportPreview() const
    {
        return m_grab && m_grab->candidate
            ? m_grab->candidate
            : m_supportPreview;
    }

    /// Local half-space shared by model rendering and picking only.
    std::array<float, 4> m_cut{};

    std::size_t m_node = 0;

    /**
     * @brief Projects support control points and
     *        updates the shared transformation gizmo.
     */
    bool syncSupport();

    /**
     * @brief Intercepts support gestures before
     *        ordinary viewport event processing.
     */
    bool supportEvent(QEvent* event);

    /**
     * @brief Rebuilds the candidate from the definition at mouse press.
     *
     * @param point Cursor position in logical pixels.
     */
    void moveSupport(QPointF point);

    std::vector<slicer::slicing::MeshIsland> m_islands;
    int m_islandIndex = -1;
    void projectIslands();

    slicer::scene::SupportCollection m_supports;

    // Temporary geometry independent of committed supports.
    std::optional<slicer::scene::Support> m_supportPreview;

    // The original indexed mesh remains available
    // independently of the OpenGL context lifecycle.
    // The island worker may finish after this viewport replaces its model.
    std::shared_ptr<const slicer::io::ImportedModel> m_model;

    // The object state borrows the original mesh.
    // Declaration order ensures that the borrowing state
    // is destroyed before its mesh owner.
    std::unique_ptr<slicer::scene::ObjectState> m_object;

    // Selection belongs to the graphical interaction state.
    // Camera navigation and OpenGL context recreation
    // preserve the current selection.
    bool m_objectSelected = false;

    std::unique_ptr<Renderer> m_renderer;

    std::unique_ptr<PlatformRenderer> m_referenceRenderer;

    slicer::camera::OrbitCamera m_camera;

    // Reference bounds extend the perspective clipping
    // interval without affecting object framing or zoom.
    std::optional<slicer::geometry::AABB> m_referenceBounds;

    QPointF m_lastMousePosition;

    // Non-owning pointer to the versioned OpenGL functions
    // managed by the current QOpenGLContext.
    //
    // Reacquire these functions after context recreation and
    // invalidate the pointer during graphical cleanup.
    QOpenGLFunctions_3_3_Core* m_gl = nullptr;

    QString m_graphicsError;

    bool m_functionsReady = false;
};