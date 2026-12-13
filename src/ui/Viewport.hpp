#pragma once

#include <QOpenGLWidget>
#include <QOpenGLFunctions_3_3_Core>
#include <QPointF>

#include <memory>
#include <optional>

#include "camera/OrbitCamera.hpp"
#include "geometry/MeshGeometry.hpp"

class Renderer;
class ReferenceRenderer;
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
 * Coordinates mesh rendering and independent spatial
 * reference rendering using a shared camera projection.
 *
 * Mathematical and geometric operations remain
 * independent of Qt and OpenGL.
 */
class Viewport : public QOpenGLWidget,
                 protected QOpenGLFunctions_3_3_Core
{
public:
    /**
     * @brief Constructs the graphical viewport.
     * @param parent Optional parent widget responsible
     *        for ownership.
     */
    explicit Viewport(QWidget* parent = nullptr);

    /**
     * @brief Releases the renderer and its OpenGL resources.
     */
    ~Viewport() override;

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
     * @brief Records the initial position of a camera drag.
     *
     * @param event Mouse button press event.
     *
     * Right-button dragging controls orbital rotation.
     * Middle-button dragging controls camera translation.
     */
    void mousePressEvent(QMouseEvent* event) override;

    /**
     * @brief Updates the camera from mouse displacement.
     *
     * @param event Mouse movement event.
     *
     * Uses logical pixel coordinates.
     * Orbital rotation takes priority when both camera
     * control buttons are pressed.
     */
    void mouseMoveEvent(QMouseEvent* event) override;

    /**
     * @brief Completes a camera drag interaction.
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
     * @brief Handles camera-related keyboard commands.
     *
     * @param event Keyboard press event.
     *
     * Pressing F frames the current scene bounds.
     */
    void keyPressEvent(QKeyEvent* event) override;

private:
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

    std::unique_ptr<Renderer> m_renderer;

    std::unique_ptr<ReferenceRenderer> m_referenceRenderer;

    slicer::camera::OrbitCamera m_camera;

    // Cache printable geometry bounds independently
    // of visual references for automatic scene framing.
    std::optional<slicer::geometry::AABB> m_sceneBounds;

    // Reference bounds extend the perspective clipping
    // interval without affecting object framing or zoom.
    std::optional<slicer::geometry::AABB> m_referenceBounds;

    QPointF m_lastMousePosition;

    bool m_functionsReady = false;
};