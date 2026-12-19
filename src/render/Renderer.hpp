#pragma once

#include <QOpenGLBuffer>
#include <QOpenGLShaderProgram>
#include <QOpenGLVertexArrayObject>
#include <QOpenGLFunctions_3_3_Core>

#include "geometry/Mesh.hpp"
#include "SceneMatrices.hpp"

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
     * @brief Renders the initialized mesh using validated uniforms.
     *
     * @param gl Initialized OpenGL 3.3 Core functions.
     * @param uniforms Model-view-projection and normal matrices
     *        prepared by the independent scene matrix module.
     * @param selected Whether the active object should be
     *        rendered using the selection highlight color.
     *
     * Object manipulation updates transformation uniforms
     * while preserving the original vertex buffer contents.
     *
     * Positions are transformed from local coordinates
     * to homogeneous clip coordinates.
     *
     * Normals are transformed into camera space using
     * the inverse-transpose linear transformation.
     *
     * @pre The renderer must be successfully initialized.
     * @pre The corresponding OpenGL context must be current.
     * @pre Uniforms must contain valid GPU coefficients.
     *
     * CPU-side uniform preparation and submission require
     * O(1) time independently of the mesh vertex count.
     */
    void renderMesh(
        QOpenGLFunctions_3_3_Core& gl,
        const slicer::render::MeshUniforms& uniforms,
        bool selected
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

    GLint m_normalLocation = -1;
    GLint m_mvpLocation = -1;
    GLint m_selectedLocation = -1;
};