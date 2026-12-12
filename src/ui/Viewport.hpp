#pragma once

#include <QOpenGLWidget>
#include <QOpenGLFunctions_3_3_Core>
#include <memory>

class Renderer;

/**
 * @brief Provides an OpenGL rendering area for the application.
 *
 * Manages the graphical context lifecycle and integrates
 * OpenGL rendering with the Qt Widgets interface.
 *
 * Mathematical and geometric operations must remain
 * independent of this class.
 */
class Viewport : public QOpenGLWidget,
                 protected QOpenGLFunctions_3_3_Core
{
public:
    /**
     * @brief Constructs the graphical viewport.
     * @param parent Optional parent widget responsible for ownership.
     */
    explicit Viewport(QWidget* parent = nullptr);
    
    /**
     * @brief Releases the renderer and its OpenGL resources.
     */
    ~Viewport() override;

protected:
    /**
     * @brief Initializes OpenGL functions and validates the context.
     *
     * Called by Qt when the OpenGL context is current.
     */
    void initializeGL() override;

    /**
     * @brief Renders the current frame.
     *
     * Called with the widget's OpenGL framebuffer bound.
     */
    void paintGL() override;

    /**
     * @brief Handles changes to the viewport dimensions.
     *
     * @param width Widget width in logical pixels.
     * @param height Widget height in logical pixels.
     */
    void resizeGL(int width, int height) override;

private:
    /**
     * @brief Releases renderer resources with the context current.
     */
    void cleanupGL();

    std::unique_ptr<Renderer> m_renderer;

    bool m_functionsReady = false;
};