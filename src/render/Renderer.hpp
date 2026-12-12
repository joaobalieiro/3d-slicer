#pragma once

#include <QOpenGLBuffer>
#include <QOpenGLShaderProgram>
#include <QOpenGLVertexArrayObject>
#include <QOpenGLFunctions_3_3_Core>

/**
 * @brief Manages OpenGL rendering resources.
 *
 * Responsible for shader programs, vertex buffers,
 * index buffers and vertex attribute configuration.
 *
 * All GPU resource operations require a compatible
 * and current OpenGL context.
 */
class Renderer
{
public:
    /**
     * @brief Initializes the renderer resources.
     *
     * @param gl Initialized OpenGL 3.3 Core functions
     *           associated with the current context.
     *
     * @return True if all resources were initialized
     *         successfully; false otherwise.
     *
     * Must be called only once per Renderer instance.
     */
    bool initialize(QOpenGLFunctions_3_3_Core& gl);

    /**
     * @brief Renders the indexed test triangle.
     *
     * Uses the previously initialized shader program,
     * vertex buffer and index buffer.
     *
     * The triangle is defined in dimensionless clip-space
     * coordinates and is intended for rendering validation.
     *
     * @param gl Initialized OpenGL 3.3 Core functions.
     *
     * @pre The renderer must be successfully initialized.
     * @pre The corresponding OpenGL context must be current.
     */
    void renderTriangle(QOpenGLFunctions_3_3_Core& gl);

private:
    /**
     * @brief Compiles and links the basic shader program.
     * @return True on success; false on failure.
     */
    bool initializeShaders();

    /**
     * @brief Creates and configures the test triangle buffers.
     *
     * The triangle uses dimensionless clip-space coordinates.
     *
     * @param gl Initialized OpenGL functions.
     * @return True if the buffers were configured successfully.
     */
    bool initializeBuffers(QOpenGLFunctions_3_3_Core& gl);

    QOpenGLShaderProgram m_shaderProgram;

    QOpenGLVertexArrayObject m_vao;

    QOpenGLBuffer m_vbo{QOpenGLBuffer::VertexBuffer};

    QOpenGLBuffer m_ebo{QOpenGLBuffer::IndexBuffer};
};