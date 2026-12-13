#include "Viewport.hpp"
#include "render/Renderer.hpp"
#include "render/ReferenceRenderer.hpp"
#include "render/ReferenceGrid.hpp"

#include <QDebug>
#include <QOpenGLContext>
#include <QSurfaceFormat>
#include <QMouseEvent>
#include <QWheelEvent>
#include <QKeyEvent>
#include <QScopeGuard>

#include <exception>
#include <stdexcept>
#include <utility>

namespace
{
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

void Viewport::replaceModel(
    std::unique_ptr<slicer::io::ImportedModel> candidate
)
{
    if (!candidate)
    {
        throw std::invalid_argument(
            "Cannot replace the scene with a null model."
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

    candidateCamera.fitToBounds(
        candidate->bounds,
        aspectRatio
    );

    const auto candidateView =
        candidateCamera.viewMatrix();

    const auto candidateProjection =
        candidateCamera.projectionMatrix(
            aspectRatio,
            *m_referenceBounds
        );

    // Validate the initial combined transformation
    // before allocating candidate GPU resources.
    Renderer::validateTransformation(
        candidateView,
        candidateProjection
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
            *this,
            candidate->imported.mesh))
    {
        throw std::runtime_error(
            "Unable to initialize the imported mesh renderer. "
            "See the application log for details."
        );
    }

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

    m_model = std::move(candidate);

    m_camera = candidateCamera;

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

    const QSurfaceFormat actualFormat = context()->format();

    const bool compatibleVersion =
        actualFormat.majorVersion() > 3 ||
        (actualFormat.majorVersion() == 3 &&
         actualFormat.minorVersion() >= 3);

    if (context()->isOpenGLES() ||
        !compatibleVersion ||
        actualFormat.profile() != QSurfaceFormat::CoreProfile)
    {
        qCritical() << "An OpenGL 3.3 Core context is required.";
        qCritical() << "Actual context format:" << actualFormat;
        return;
    }

    if (!initializeOpenGLFunctions())
    {
        qCritical() << "Failed to initialize OpenGL functions.";
        return;
    }

    m_functionsReady = true;

    qInfo() << "OpenGL initialized successfully.";

    qInfo() << "OpenGL version:"
            << reinterpret_cast<const char*>(glGetString(GL_VERSION));

    qInfo() << "OpenGL vendor:"
            << reinterpret_cast<const char*>(glGetString(GL_VENDOR));

    qInfo() << "OpenGL renderer:"
            << reinterpret_cast<const char*>(glGetString(GL_RENDERER));

    qInfo() << "GLSL version:"
            << reinterpret_cast<const char*>(
                   glGetString(GL_SHADING_LANGUAGE_VERSION));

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
        // Spatial references are available even when
        // no printable model has been imported.
        const auto references =
            slicer::render::buildReferenceGrid();

        auto referenceRenderer =
            std::make_unique<ReferenceRenderer>();

        if (!referenceRenderer->initialize(
                *this,
                references))
        {
            qCritical()
                << "Reference renderer initialization failed.";

            return;
        }

        m_referenceRenderer =
            std::move(referenceRenderer);

        m_referenceBounds = references.bounds;
    }
    catch (const std::exception& error)
    {
        qCritical()
            << "Reference scene preparation failed:"
            << error.what();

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
                *this,
                m_model->imported.mesh))
        {
            qCritical()
                << "Retained model renderer initialization failed.";

            return;
        }

        m_renderer = std::move(renderer);

        // Preserve the existing camera state when
        // reconstructing resources for the same model.
        qInfo() << "Retained model renderer restored.";
    }
    catch (const std::exception& error)
    {
        qCritical()
            << "Retained model restoration failed:"
            << error.what();
    }
}

void Viewport::paintGL()
{
    if (!m_functionsReady)
    {
        return;
    }

    // Both mesh and reference rendering share
    // the same depth testing configuration.
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LESS);
    glDepthMask(GL_TRUE);

    // Back-face culling applies to triangular geometry.
    // Independent line primitives are not face-culled.
    glEnable(GL_CULL_FACE);
    glCullFace(GL_BACK);
    glFrontFace(GL_CCW);

    glClearColor(
        0.125f,
        0.145f,
        0.180f,
        1.0f
    );

    glClearDepth(1.0);
    glClearStencil(0);

    // Clear the framebuffer once for the entire scene.
    // Both renderers must retain the same depth buffer.
    glClear(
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

        const auto view =
            m_camera.viewMatrix();

        // Extend the clipping interval to include
        // the spatial references without modifying
        // orbital camera state or object framing.
        const auto projection =
            m_camera.projectionMatrix(
                aspectRatio,
                *m_referenceBounds
            );

        // Render opaque mesh geometry only when an
        // active graphical mesh representation exists.
        //
        // Its visible surfaces populate the depth buffer
        // before spatial reference rendering.
        if (m_renderer)
        {
            m_renderer->renderMesh(
                *this,
                view,
                projection
            );
        }

        // Render spatial references using the same
        // camera matrices and existing depth buffer.
        //
        // Reference lines behind visible mesh surfaces
        // are rejected by the depth test.
        m_referenceRenderer->render(
            *this,
            view,
            projection
        );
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

        glGetFramebufferAttachmentParameteriv(
            GL_FRAMEBUFFER,
            attachment,
            GL_FRAMEBUFFER_ATTACHMENT_OBJECT_TYPE,
            &attachmentType
        );

        if (attachmentType != GL_NONE)
        {
            glGetFramebufferAttachmentParameteriv(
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

void Viewport::mousePressEvent(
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

void Viewport::mouseMoveEvent(
    QMouseEvent* event
)
{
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

            m_camera.orbit(
                deltaAzimuth,
                deltaElevation
            );
        }
        else if (panActive && height() > 0)
        {
            // Both mouse displacement and viewport
            // height are expressed in logical pixels.
            m_camera.pan(
                displacement.x(),
                displacement.y(),
                static_cast<double>(height())
            );
        }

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
        m_camera.zoom(wheelSteps);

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
// CAMERA KEYBOARD INTERACTION
// =============================================================

void Viewport::keyPressEvent(
    QKeyEvent* event
)
{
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

    QOpenGLWidget::keyPressEvent(event);
}

// =============================================================
// AUTOMATIC SCENE FRAMING
// =============================================================

void Viewport::fitScene()
{
    if (
        !m_functionsReady ||
        !m_model ||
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
            m_model->bounds,
            aspectRatio
        );

        const auto view =
            candidateCamera.viewMatrix();

        const auto projection =
            candidateCamera.projectionMatrix(
                aspectRatio,
                *m_referenceBounds
            );

        Renderer::validateTransformation(
            view,
            projection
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