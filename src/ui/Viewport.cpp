#include "Viewport.hpp"
#include "render/Renderer.hpp"

#include <QDebug>
#include <QOpenGLContext>
#include <QSurfaceFormat>

#include <utility>

Viewport::Viewport(QWidget* parent)
    : QOpenGLWidget(parent)
{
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

    auto renderer = std::make_unique<Renderer>();

    if (!renderer->initialize(*this))
    {
        qCritical() << "Renderer initialization failed.";
        return;
    }

    m_renderer = std::move(renderer);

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

    // Configure the rendering state for the current frame.
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LESS);
    glDepthMask(GL_TRUE);

    glClearColor(0.125f, 0.145f, 0.180f, 1.0f);
    glClearDepth(1.0);
    glClearStencil(0);

    // Reset the framebuffer before rendering the scene.
    glClear(
        GL_COLOR_BUFFER_BIT |
        GL_DEPTH_BUFFER_BIT |
        GL_STENCIL_BUFFER_BIT
    );

    if (m_renderer)
    {
        m_renderer->renderTriangle(*this);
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

void Viewport::cleanupGL()
{
    if (!m_renderer)
    {
        return;
    }

    makeCurrent();

    m_renderer.reset();

    doneCurrent();

    m_functionsReady = false;

    disconnect(
        context(),
        &QOpenGLContext::aboutToBeDestroyed,
        this,
        &Viewport::cleanupGL
    );

    qInfo() << "Renderer resources released.";
}