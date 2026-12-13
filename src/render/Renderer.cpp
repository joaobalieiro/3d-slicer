#include "Renderer.hpp"
#include "RenderMesh.hpp"

#include <QDebug>

#include <array>
#include <cmath>
#include <exception>
#include <limits>
#include <stdexcept>

#include "math/Matrix.hpp"

namespace
{
    std::array<GLfloat, 16> toGpuMatrix(
        const slicer::math::Matrix4& matrix
    )
    {
        std::array<GLfloat, 16> result{};

        constexpr double limit =
            static_cast<double>(
                std::numeric_limits<GLfloat>::max()
            );

        // Matrix4 already uses column-major storage.
        const auto& elements = matrix.elements();

        for (
            std::size_t i = 0;
            i < elements.size();
            ++i
        )
        {
            const double value = elements[i];

            if (!std::isfinite(value) ||
                value > limit ||
                value < -limit)
            {
                throw std::overflow_error(
                    "Matrix coefficient exceeds the GPU float range."
                );
            }

            result[i] = static_cast<GLfloat>(value);
        }

        return result;
    }
}

bool Renderer::initialize(
    QOpenGLFunctions_3_3_Core& gl,
    const slicer::geometry::Mesh& mesh
)
{
    if (!initializeShaders())
    {
        return false;
    }

    if (!initializeBuffers(gl, mesh))
    {
        return false;
    }

    qInfo() << "Renderer initialized successfully.";

    return true;
}

void Renderer::validateTransformation(
    const slicer::math::Matrix4& view,
    const slicer::math::Matrix4& projection
)
{
    using namespace slicer::math;

    // Match the transformation used by renderMesh.
    // The model remains in its original coordinates.
    const Matrix4 model = identity();

    const Matrix4 mvp = multiply(
        projection,
        multiply(view, model)
    );

    // Reuse the existing checked conversion function
    // without allocating resources or uploading uniforms.
    (void)toGpuMatrix(model);
    (void)toGpuMatrix(mvp);
}

void Renderer::renderMesh(
    QOpenGLFunctions_3_3_Core& gl,
    const slicer::math::Matrix4& view,
    const slicer::math::Matrix4& projection
)
{
    if (m_vertexCount == 0)
    {
        return;
    }

    using namespace slicer::math;

    std::array<GLfloat, 16> gpuModel{};
    std::array<GLfloat, 16> gpuMvp{};

    try
    {
        // Camera interaction changes the view and
        // projection matrices, not the model geometry.
        const Matrix4 model = identity();

        const Matrix4 mvp = multiply(
            projection,
            multiply(view, model)
        );

        gpuModel = toGpuMatrix(model);
        gpuMvp = toGpuMatrix(mvp);
    }
    catch (const std::exception& error)
    {
        qCritical() << "Matrix preparation failed:"
                    << error.what();

        return;
    }

    if (!m_shaderProgram.bind())
    {
        qCritical() << "Failed to bind shader program.";
        return;
    }

    // Column-major matrix data is uploaded without
    // transposition. GLSL uses column-vector mathematics.
    gl.glUniformMatrix4fv(
        m_modelLocation,
        1,
        GL_FALSE,
        gpuModel.data()
    );

    gl.glUniformMatrix4fv(
        m_mvpLocation,
        1,
        GL_FALSE,
        gpuMvp.data()
    );

    {
        QOpenGLVertexArrayObject::Binder vaoBinder(&m_vao);

        gl.glDrawArrays(
            GL_TRIANGLES,
            0,
            m_vertexCount
        );
    }

    m_shaderProgram.release();

    const GLenum error = gl.glGetError();

    if (error != GL_NO_ERROR)
    {
        qCritical() << "OpenGL rendering error:" << error;
    }
}

bool Renderer::initializeShaders()
{
    if (!m_shaderProgram.addShaderFromSourceFile(
            QOpenGLShader::Vertex,
            ":/shaders/basic.vert"))
    {
        qCritical() << "Vertex shader compilation failed:"
                    << m_shaderProgram.log();

        return false;
    }

    if (!m_shaderProgram.addShaderFromSourceFile(
            QOpenGLShader::Fragment,
            ":/shaders/basic.frag"))
    {
        qCritical() << "Fragment shader compilation failed:"
                    << m_shaderProgram.log();

        return false;
    }

    if (!m_shaderProgram.link())
    {
        qCritical() << "Shader program linking failed:"
                    << m_shaderProgram.log();

        return false;
    }

    m_modelLocation =
        m_shaderProgram.uniformLocation("uModel");

    m_mvpLocation =
        m_shaderProgram.uniformLocation("uMVP");

    if (m_modelLocation < 0 ||
        m_mvpLocation < 0)
    {
        qCritical() << "Required matrix uniforms are unavailable.";

        return false;
    }

    qInfo() << "Shader program linked successfully.";

    qInfo() << "Matrix uniforms located successfully.";

    return true;
}

bool Renderer::initializeBuffers(
    QOpenGLFunctions_3_3_Core& gl,
    const slicer::geometry::Mesh& mesh
)
{
    using slicer::render::RenderMesh;
    using slicer::render::buildRenderMesh;

    const RenderMesh data = buildRenderMesh(mesh);

    if (data.vertexCount() == 0)
    {
        qCritical() << "Mesh has no renderable triangles.";
        return false;
    }

    // QOpenGLBuffer::allocate accepts a signed int byte count.
    if (data.attributes.size() >
        static_cast<std::size_t>(
            std::numeric_limits<int>::max()
        ) / sizeof(float))
    {
        qCritical() << "Mesh exceeds the supported VBO size.";
        return false;
    }

    // glDrawArrays accepts a GLsizei vertex count.
    if (data.vertexCount() >
        static_cast<std::size_t>(
            std::numeric_limits<GLsizei>::max()
        ))
    {
        qCritical() << "Mesh exceeds the supported draw count.";
        return false;
    }

    static_assert(sizeof(float) == sizeof(GLfloat));

    const int vertexBytes =
        static_cast<int>(
            data.attributes.size() * sizeof(float)
        );

    constexpr GLsizei stride =
        static_cast<GLsizei>(
            RenderMesh::componentsPerVertex * sizeof(float)
        );

    if (!m_vao.create())
    {
        qCritical() << "Failed to create VAO.";
        return false;
    }

    GLint actualVertexBytes = 0;

    {
        QOpenGLVertexArrayObject::Binder vaoBinder(&m_vao);

        if (!m_vbo.create() || !m_vbo.bind())
        {
            qCritical() << "Failed to initialize VBO.";
            return false;
        }

        m_vbo.setUsagePattern(QOpenGLBuffer::StaticDraw);

        m_vbo.allocate(
            data.attributes.data(),
            vertexBytes
        );

        gl.glGetBufferParameteriv(
            GL_ARRAY_BUFFER,
            GL_BUFFER_SIZE,
            &actualVertexBytes
        );

        // Position: first three components of each record.
        gl.glVertexAttribPointer(
            0,
            3,
            GL_FLOAT,
            GL_FALSE,
            stride,
            nullptr
        );

        gl.glEnableVertexAttribArray(0);

        // Normal: next three components of each record.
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

    const GLenum error = gl.glGetError();

    if (error != GL_NO_ERROR)
    {
        qCritical() << "OpenGL buffer initialization error:"
                    << error;

        return false;
    }

    if (actualVertexBytes != vertexBytes)
    {
        qCritical() << "Unexpected GPU buffer size.";
        return false;
    }

    m_vertexCount =
        static_cast<GLsizei>(data.vertexCount());

    qInfo() << "VAO configured successfully.";

    qInfo() << "VBO allocated:"
            << actualVertexBytes << "bytes";

    qInfo() << "Source vertex count:"
            << mesh.vertexCount();

    qInfo() << "Source face count:"
            << mesh.faceCount();

    qInfo() << "Render vertex count:"
            << m_vertexCount;

    qInfo() << "Rendered triangle count:"
            << m_vertexCount / 3;

    qInfo() << "Skipped face count:"
            << data.skippedFaceCount;

    return true;
}