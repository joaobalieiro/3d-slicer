#include "Viewport.hpp"
#include "render/Renderer.hpp"
#include "render/ReferenceRenderer.hpp"
#include "render/ReferenceGrid.hpp"
#include "geometry/MeshPrimitives.hpp"

#include <QDebug>
#include <QOpenGLContext>
#include <QSurfaceFormat>
#include <QMouseEvent>
#include <QWheelEvent>
#include <QKeyEvent>

#include <exception>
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

    try
    {
        const auto cube =
            slicer::geometry::makeCube(20.0);

        const auto bounds =
            slicer::geometry::boundingBox(cube);

        if (!bounds)
        {
            qCritical()
                << "Reference mesh has no scene bounds.";

            return;
        }

        // Generate the spatial reference attributes
        // once during graphical resource initialization.
        const auto references =
            slicer::render::buildReferenceGrid();

        auto renderer =
            std::make_unique<Renderer>();

        auto referenceRenderer =
            std::make_unique<ReferenceRenderer>();

        if (!renderer->initialize(*this, cube))
        {
            qCritical()
                << "Renderer initialization failed.";

            return;
        }

        if (!referenceRenderer->initialize(
                *this,
                references))
        {
            qCritical()
                << "Reference renderer initialization failed.";

            return;
        }

        // Commit both renderers only after successful
        // initialization of their GPU resources.
        //
        // Local renderer instances are destroyed with
        // the OpenGL context still current on failure.
        m_renderer = std::move(renderer);

        m_referenceRenderer =
            std::move(referenceRenderer);

        // Printable geometry and visual references
        // maintain independent world-space bounds.
        m_sceneBounds = bounds;

        m_referenceBounds = references.bounds;
    }
    catch (const std::exception& error)
    {
        qCritical()
            << "Scene preparation failed:"
            << error.what();

        return;
    }
    connect(
        context(),
        &QOpenGLContext::aboutToBeDestroyed,
        this,
        &Viewport::cleanupGL,
        Qt::DirectConnection
    );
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
        !m_renderer ||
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

        // Render opaque mesh geometry first.
        // Its visible surfaces populate the depth buffer.
        m_renderer->renderMesh(
            *this,
            view,
            projection
        );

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
        m_renderer &&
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
        !m_renderer ||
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
        m_renderer &&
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
    if (!m_functionsReady || !m_renderer)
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
        !m_renderer ||
        !m_sceneBounds ||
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

        m_camera.fitToBounds(
            *m_sceneBounds,
            aspectRatio
        );

        update();
    }
    catch (const std::exception& error)
    {
        qWarning() << "Camera framing rejected:"
                   << error.what();
    }
}

void Viewport::cleanupGL()
{
    if (
        !m_renderer &&
        !m_referenceRenderer
    )
    {
        return;
    }

    // Both renderers own OpenGL resources that
    // must be released with the context current.
    makeCurrent();

    m_referenceRenderer.reset();

    m_renderer.reset();

    // Cached bounds belong to the initialized
    // graphical scene and its visual references.
    m_sceneBounds.reset();

    m_referenceBounds.reset();

    doneCurrent();

    m_functionsReady = false;

    disconnect(
        context(),
        &QOpenGLContext::aboutToBeDestroyed,
        this,
        &Viewport::cleanupGL
    );

    qInfo() << "Renderer resources released.";

    qInfo() << "Reference renderer resources released.";
}