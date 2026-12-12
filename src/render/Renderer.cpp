#include "Renderer.hpp"

#include <QDebug>

#include <array>

bool Renderer::initialize(QOpenGLFunctions_3_3_Core& gl)
{
    if (!initializeShaders())
    {
        return false;
    }

    if (!initializeBuffers(gl))
    {
        return false;
    }

    qInfo() << "Renderer initialized successfully.";

    return true;
}

void Renderer::renderTriangle(QOpenGLFunctions_3_3_Core& gl)
{
    if (!m_shaderProgram.bind())
    {
        qCritical() << "Failed to bind shader program.";
        return;
    }

    {
        // Binding the VAO restores the vertex attribute
        // configuration and the associated index buffer.
        QOpenGLVertexArrayObject::Binder vaoBinder(&m_vao);

        gl.glDrawElements(
            GL_TRIANGLES,
            3,
            GL_UNSIGNED_INT,
            nullptr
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

    qInfo() << "Shader program linked successfully.";

    return true;
}

bool Renderer::initializeBuffers(QOpenGLFunctions_3_3_Core& gl)
{
    // Dimensionless positions used exclusively for rendering validation.
    constexpr std::array<GLfloat, 9> vertices = {
        -0.5f, -0.5f, 0.0f,
         0.5f, -0.5f, 0.0f,
         0.0f,  0.5f, 0.0f
    };

    constexpr std::array<GLuint, 3> indices = {
        0, 1, 2
    };

    constexpr int vertexBytes =
        static_cast<int>(vertices.size() * sizeof(GLfloat));

    constexpr int indexBytes =
        static_cast<int>(indices.size() * sizeof(GLuint));

    if (!m_vao.create())
    {
        qCritical() << "Failed to create VAO.";
        return false;
    }

    GLint actualVertexBytes = 0;
    GLint actualIndexBytes = 0;

    {
        // The binder releases the VAO automatically when leaving scope.
        QOpenGLVertexArrayObject::Binder vaoBinder(&m_vao);

        if (!m_vbo.create() || !m_vbo.bind())
        {
            qCritical() << "Failed to initialize VBO.";
            return false;
        }

        m_vbo.setUsagePattern(QOpenGLBuffer::StaticDraw);

        m_vbo.allocate(vertices.data(), vertexBytes);

        gl.glGetBufferParameteriv(
            GL_ARRAY_BUFFER,
            GL_BUFFER_SIZE,
            &actualVertexBytes
        );

        if (!m_ebo.create() || !m_ebo.bind())
        {
            qCritical() << "Failed to initialize EBO.";
            return false;
        }

        m_ebo.setUsagePattern(QOpenGLBuffer::StaticDraw);

        m_ebo.allocate(indices.data(), indexBytes);

        gl.glGetBufferParameteriv(
            GL_ELEMENT_ARRAY_BUFFER,
            GL_BUFFER_SIZE,
            &actualIndexBytes
        );

        // Match the position attribute declared in basic.vert.
        gl.glVertexAttribPointer(
            0,
            3,
            GL_FLOAT,
            GL_FALSE,
            3 * sizeof(GLfloat),
            nullptr
        );

        gl.glEnableVertexAttribArray(0);

        m_vbo.release();

        // Keep the EBO associated with the VAO.
        // Releasing it here would remove that association.
    }

    const GLenum error = gl.glGetError();

    if (error != GL_NO_ERROR)
    {
        qCritical() << "OpenGL buffer initialization error:" << error;
        return false;
    }

    if (actualVertexBytes != vertexBytes ||
        actualIndexBytes != indexBytes)
    {
        qCritical() << "Unexpected GPU buffer size.";
        return false;
    }

    qInfo() << "VAO configured successfully.";

    qInfo() << "VBO allocated:" << actualVertexBytes << "bytes";

    qInfo() << "EBO allocated:" << actualIndexBytes << "bytes";

    qInfo() << "Vertex count:" << vertices.size() / 3;

    qInfo() << "Index count:" << indices.size();

    return true;
}