#include "ReferenceRenderer.hpp"

#include <QDebug>

#include <array>
#include <cmath>
#include <exception>
#include <limits>
#include <stdexcept>

namespace
{
    // =========================================================
    // GPU MATRIX CONVERSION
    // =========================================================

    std::array<GLfloat, 16> toGpuMatrix(
        const slicer::math::Matrix4& matrix
    )
    {
        std::array<GLfloat, 16> result{};

        constexpr double limit =
            static_cast<double>(
                std::numeric_limits<GLfloat>::max()
            );

        // Matrix4 already stores its coefficients
        // in the column-major order expected by GLSL.
        const auto& elements =
            matrix.elements();

        for (
            std::size_t i = 0;
            i < elements.size();
            ++i
        )
        {
            const double value = elements[i];

            if (
                !std::isfinite(value) ||
                value > limit ||
                value < -limit
            )
            {
                throw std::overflow_error(
                    "Reference matrix coefficient "
                    "exceeds the GPU float range."
                );
            }

            result[i] =
                static_cast<GLfloat>(value);
        }

        return result;
    }
}

// =============================================================
// REFERENCE RENDERER INITIALIZATION
// =============================================================

bool ReferenceRenderer::initialize(
    QOpenGLFunctions_3_3_Core& gl,
    const slicer::render::ReferenceGrid& references
)
{
    if (!initializeShaders())
    {
        return false;
    }

    if (!initializeBuffers(gl, references))
    {
        return false;
    }

    qInfo() << "Reference renderer initialized successfully.";

    return true;
}

// =============================================================
// REFERENCE LINE RENDERING
// =============================================================

void ReferenceRenderer::render(
    QOpenGLFunctions_3_3_Core& gl,
    const slicer::math::Matrix4& view,
    const slicer::math::Matrix4& projection
)
{
    if (m_vertexCount == 0)
    {
        return;
    }

    std::array<GLfloat, 16> gpuVp{};

    try
    {
        // Reference vertices are already defined in
        // world coordinates. No model matrix is required.
        const auto vp =
            slicer::math::multiply(
                projection,
                view
            );

        gpuVp = toGpuMatrix(vp);
    }
    catch (const std::exception& error)
    {
        qCritical()
            << "Reference matrix preparation failed:"
            << error.what();

        return;
    }

    if (!m_shaderProgram.bind())
    {
        qCritical()
            << "Failed to bind reference shader program.";

        return;
    }

    // Upload column-major coefficients without transposition.
    gl.glUniformMatrix4fv(
        m_vpLocation,
        1,
        GL_FALSE,
        gpuVp.data()
    );

    // Use the standard portable line width.
    gl.glLineWidth(1.0f);

    {
        QOpenGLVertexArrayObject::Binder vaoBinder(
            &m_vao
        );

        // Each pair of consecutive vertices represents
        // one independent line segment.
        gl.glDrawArrays(
            GL_LINES,
            0,
            m_vertexCount
        );
    }

    m_shaderProgram.release();

    const GLenum error =
        gl.glGetError();

    if (error != GL_NO_ERROR)
    {
        qCritical()
            << "OpenGL reference rendering error:"
            << error;
    }
}

// =============================================================
// REFERENCE SHADER INITIALIZATION
// =============================================================

bool ReferenceRenderer::initializeShaders()
{
    if (!m_shaderProgram.addShaderFromSourceFile(
            QOpenGLShader::Vertex,
            ":/shaders/reference.vert"))
    {
        qCritical()
            << "Reference vertex shader compilation failed:"
            << m_shaderProgram.log();

        return false;
    }

    if (!m_shaderProgram.addShaderFromSourceFile(
            QOpenGLShader::Fragment,
            ":/shaders/reference.frag"))
    {
        qCritical()
            << "Reference fragment shader compilation failed:"
            << m_shaderProgram.log();

        return false;
    }

    if (!m_shaderProgram.link())
    {
        qCritical()
            << "Reference shader program linking failed:"
            << m_shaderProgram.log();

        return false;
    }

    m_vpLocation =
        m_shaderProgram.uniformLocation("uVP");

    if (m_vpLocation < 0)
    {
        qCritical()
            << "Reference transformation uniform is unavailable.";

        return false;
    }

    qInfo()
        << "Reference shader program linked successfully.";

    return true;
}

// =============================================================
// REFERENCE BUFFER INITIALIZATION
// =============================================================

bool ReferenceRenderer::initializeBuffers(
    QOpenGLFunctions_3_3_Core& gl,
    const slicer::render::ReferenceGrid& references
)
{
    using slicer::render::ReferenceGrid;

    constexpr std::size_t componentsPerLine =
        2 * ReferenceGrid::componentsPerVertex;

    // Reject empty or incomplete line records before
    // accessing or uploading their attribute storage.
    if (
        references.attributes.empty() ||
        references.attributes.size() %
            componentsPerLine != 0
    )
    {
        qCritical()
            << "Invalid reference line attribute layout.";

        return false;
    }

    // QOpenGLBuffer::allocate accepts a signed
    // integer byte count.
    if (
        references.attributes.size() >
        static_cast<std::size_t>(
            std::numeric_limits<int>::max()
        ) / sizeof(float)
    )
    {
        qCritical()
            << "Reference geometry exceeds the supported VBO size.";

        return false;
    }

    // glDrawArrays accepts a GLsizei vertex count.
    if (
        references.vertexCount() >
        static_cast<std::size_t>(
            std::numeric_limits<GLsizei>::max()
        )
    )
    {
        qCritical()
            << "Reference geometry exceeds the supported draw count.";

        return false;
    }

    // Validate position and color records before
    // transferring attributes to the graphics device.
    for (
        std::size_t i = 0;
        i < references.attributes.size();
        i += ReferenceGrid::componentsPerVertex
    )
    {
        for (
            std::size_t component = 0;
            component < 6;
            ++component
        )
        {
            const float value =
                references.attributes[i + component];

            if (!std::isfinite(value))
            {
                qCritical()
                    << "Reference attribute must be finite.";

                return false;
            }

            // The last three components represent
            // normalized red, green and blue values.
            if (
                component >= 3 &&
                (value < 0.0f || value > 1.0f)
            )
            {
                qCritical()
                    << "Reference color is outside the RGB range.";

                return false;
            }
        }
    }

    static_assert(sizeof(float) == sizeof(GLfloat));

    const int vertexBytes =
        static_cast<int>(
            references.attributes.size() *
            sizeof(float)
        );

    constexpr GLsizei stride =
        static_cast<GLsizei>(
            ReferenceGrid::componentsPerVertex *
            sizeof(float)
        );

    if (!m_vao.create())
    {
        qCritical()
            << "Failed to create reference VAO.";

        return false;
    }

    GLint actualVertexBytes = 0;

    {
        QOpenGLVertexArrayObject::Binder vaoBinder(
            &m_vao
        );

        if (!m_vbo.create() || !m_vbo.bind())
        {
            qCritical()
                << "Failed to initialize reference VBO.";

            return false;
        }

        // Reference geometry is fixed during normal
        // camera interaction and requires one upload.
        m_vbo.setUsagePattern(
            QOpenGLBuffer::StaticDraw
        );

        m_vbo.allocate(
            references.attributes.data(),
            vertexBytes
        );

        gl.glGetBufferParameteriv(
            GL_ARRAY_BUFFER,
            GL_BUFFER_SIZE,
            &actualVertexBytes
        );

        // Attribute 0: world-space position.
        gl.glVertexAttribPointer(
            0,
            3,
            GL_FLOAT,
            GL_FALSE,
            stride,
            nullptr
        );

        gl.glEnableVertexAttribArray(0);

        // Attribute 1: normalized RGB color.
        // The color starts after three position floats.
        gl.glVertexAttribPointer(
            1,
            3,
            GL_FLOAT,
            GL_FALSE,
            stride,
            reinterpret_cast<const void*>(
                3 * sizeof(float)
            )
        );

        gl.glEnableVertexAttribArray(1);

        m_vbo.release();
    }

    const GLenum error =
        gl.glGetError();

    if (error != GL_NO_ERROR)
    {
        qCritical()
            << "OpenGL reference buffer initialization error:"
            << error;

        return false;
    }

    if (actualVertexBytes != vertexBytes)
    {
        qCritical()
            << "Unexpected reference GPU buffer size.";

        return false;
    }

    m_vertexCount =
        static_cast<GLsizei>(
            references.vertexCount()
        );

    qInfo()
        << "Reference VAO configured successfully.";

    qInfo()
        << "Reference VBO allocated:"
        << actualVertexBytes
        << "bytes";

    qInfo()
        << "Reference vertex count:"
        << m_vertexCount;

    qInfo()
        << "Reference line count:"
        << references.lineCount();

    return true;
}