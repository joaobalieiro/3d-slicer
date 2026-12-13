#pragma once

#include <QOpenGLBuffer>
#include <QOpenGLShaderProgram>
#include <QOpenGLVertexArrayObject>
#include <QOpenGLFunctions_3_3_Core>

#include "geometry/Mesh.hpp"
#include "math/Matrix.hpp"

/**
 * @brief Manages OpenGL mesh rendering resources.
 *
 * Responsible for shader programs, vertex buffers,
 * vertex attributes and transformation uniforms.
 *
 * All GPU resource operations require a compatible
 * and current OpenGL context.
 */
class Renderer
{
public:
    /**
     * @brief Initializes resources for rendering a mesh.
     *
     * @param gl Initialized OpenGL 3.3 Core functions.
     * @param mesh Source indexed triangular mesh.
     *
     * @return True if initialization succeeds.
     *
     * The source mesh is converted to expanded
     * flat-shaded vertex attributes.
     *
     * Must be called only once per Renderer instance.
     *
     * Exceptions from CPU-side mesh preparation
     * may propagate to the caller.
     */
    bool initialize(
        QOpenGLFunctions_3_3_Core& gl,
        const slicer::geometry::Mesh& mesh
    );

    /**
     * @brief Validates the current mesh transformation
     *        for GPU single-precision representation.
     *
     * @param view World-to-camera transformation matrix.
     * @param projection Perspective projection matrix.
     *
     * Uses the current identity model transformation
     * and the same numerical conversion policy applied
     * during mesh rendering.
     *
     * Does not allocate GPU resources, modify renderer
     * state or require a current OpenGL context.
     *
     * Successful validation guarantees finite converted
     * matrix coefficients, not exact single-precision
     * representation or rasterization accuracy.
     *
     * @throws std::overflow_error if matrix calculations
     *         or coefficient conversion exceed the
     *         supported numerical range.
     */
    static void validateTransformation(
        const slicer::math::Matrix4& view,
        const slicer::math::Matrix4& projection
    );

    /**
     * @brief Renders the initialized mesh using supplied
     *        view and projection matrices.
     *
     * @param gl Initialized OpenGL 3.3 Core functions.
     * @param view World-to-camera transformation matrix.
     * @param projection Perspective projection matrix.
     *
     * The model transformation remains the identity matrix.
     * Camera interaction is managed externally.
     *
     * Matrix coefficients are converted to single
     * precision before being uploaded to the GPU.
     *
     * Rendering does not modify the source mesh or
     * rebuild its vertex buffers.
     *
     * @pre The renderer must be successfully initialized.
     * @pre The corresponding OpenGL context must be current.
     */
    void renderMesh(
        QOpenGLFunctions_3_3_Core& gl,
        const slicer::math::Matrix4& view,
        const slicer::math::Matrix4& projection
    );

private:
    /**
     * @brief Compiles and links the basic shader program.
     * @return True on success; false on failure.
     */
    bool initializeShaders();

    /**
     * @brief Uploads expanded mesh attributes to the GPU.
     *
     * Configures interleaved positions and face normals.
     *
     * @param gl Initialized OpenGL functions.
     * @param mesh Source indexed triangular mesh.
     *
     * @return True if the buffer and VAO are valid.
     */
    bool initializeBuffers(
        QOpenGLFunctions_3_3_Core& gl,
        const slicer::geometry::Mesh& mesh
    );

    QOpenGLShaderProgram m_shaderProgram;

    QOpenGLVertexArrayObject m_vao;

    QOpenGLBuffer m_vbo{QOpenGLBuffer::VertexBuffer};

    GLsizei m_vertexCount = 0;

    GLint m_modelLocation = -1;
    GLint m_mvpLocation = -1;
};