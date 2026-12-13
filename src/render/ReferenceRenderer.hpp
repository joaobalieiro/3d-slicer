#pragma once

#include <QOpenGLBuffer>
#include <QOpenGLShaderProgram>
#include <QOpenGLVertexArrayObject>
#include <QOpenGLFunctions_3_3_Core>

#include "ReferenceGrid.hpp"
#include "math/Matrix.hpp"

/**
 * @brief Manages OpenGL resources for spatial reference lines.
 *
 * Renders the Cartesian grid and axes independently
 * of triangular mesh geometry.
 *
 * Uses dedicated shaders and interleaved position
 * and RGB color attributes.
 *
 * Reference geometry remains stationary in world space.
 *
 * All GPU resource operations require a compatible
 * and current OpenGL context.
 */
class ReferenceRenderer
{
public:
    /**
     * @brief Initializes the reference rendering resources.
     *
     * @param gl Initialized OpenGL 3.3 Core functions.
     * @param references CPU-side reference line attributes.
     *
     * Creates the shader program, vertex array object
     * and static vertex buffer.
     *
     * Does not retain a reference to the CPU-side
     * attribute storage after initialization.
     *
     * @return True if initialization succeeds.
     *
     * @pre Must be called only once per instance.
     * @pre A compatible OpenGL context must be current.
     */
    bool initialize(
        QOpenGLFunctions_3_3_Core& gl,
        const slicer::render::ReferenceGrid& references
    );

    /**
     * @brief Renders the initialized spatial references.
     *
     * @param gl Initialized OpenGL 3.3 Core functions.
     * @param view World-to-camera transformation matrix.
     * @param projection Perspective projection matrix.
     *
     * Uses independent GL_LINES primitives.
     *
     * The supplied matrices must match those used
     * to render the scene mesh.
     *
     * Camera movement updates the transformation
     * uniform without rebuilding reference buffers.
     *
     * Depth testing and framebuffer management are
     * controlled externally by the viewport.
     *
     * @pre The renderer must be successfully initialized.
     * @pre The corresponding OpenGL context must be current.
     */
    void render(
        QOpenGLFunctions_3_3_Core& gl,
        const slicer::math::Matrix4& view,
        const slicer::math::Matrix4& projection
    );

private:
    /**
     * @brief Compiles and links the reference shader program.
     * @return True on success; false on failure.
     */
    bool initializeShaders();

    /**
     * @brief Uploads reference line attributes to the GPU.
     *
     * @param gl Initialized OpenGL functions.
     * @param references Interleaved position and color records.
     *
     * Configures the vertex buffer and vertex array
     * object for independent line rendering.
     *
     * @return True if the GPU resources are valid.
     */
    bool initializeBuffers(
        QOpenGLFunctions_3_3_Core& gl,
        const slicer::render::ReferenceGrid& references
    );

    QOpenGLShaderProgram m_shaderProgram;

    QOpenGLVertexArrayObject m_vao;

    QOpenGLBuffer m_vbo{QOpenGLBuffer::VertexBuffer};

    GLsizei m_vertexCount = 0;

    GLint m_vpLocation = -1;
};