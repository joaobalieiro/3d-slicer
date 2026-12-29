#pragma once

#include <QOpenGLBuffer>
#include <QOpenGLTexture>
#include <vector>
#include <QOpenGLShaderProgram>
#include <QOpenGLVertexArrayObject>
#include <QOpenGLFunctions_3_3_Core>

#include <map>
#include <memory>
#include <utility>

#include "RenderMesh.hpp"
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
     * @param data Validated CPU attributes ready for immediate upload.
     *
     * @return True if initialization succeeds.
     *
     * Must be called only once per Renderer instance, with a current
     * context. The CPU buffer remains owned by the caller and is never
     * retained by this renderer.
     */
    bool initialize(
        QOpenGLFunctions_3_3_Core& gl,
        const slicer::render::IndexedRenderMesh& data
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
     * @param support Optional immutable support mesh in world mm.
     * @param invalid Draw a rejected preview in red.
     * @param aboveContact Draw a nonblocking height warning in yellow.
     * @param cut Local plane for the model only, zero disables it.
     *
     * Draw the model first to discard expired buffers.
     * New support uploads cost O(F).
     * Cached support lookup costs O(log S).
     *
     * @throws std::exception If conversion or allocation fails.
     */
    void renderMesh(
        QOpenGLFunctions_3_3_Core& gl,
        const slicer::render::MeshUniforms& uniforms,
        bool selected,
        const std::shared_ptr<const slicer::geometry::Mesh>& support = {},
        bool invalid = false,
        std::array<float, 4> cut = {},
        bool aboveContact = false
    );

private:
    /**
     * @brief Compiles and links the basic shader program.
     * @return True on success; false on failure.
     */
    bool initializeShaders(bool rgb);

    /**
     * @brief GPU resources belonging to one immutable mesh.
     *
     * Small support meshes retain the original interleaved layout.
     */
    struct Buffers
    {
        bool initializeBuffers(
            QOpenGLFunctions_3_3_Core& gl,
            const slicer::render::RenderMesh& data
        );

        QOpenGLVertexArrayObject m_vao;

        QOpenGLBuffer m_vbo{
            QOpenGLBuffer::VertexBuffer
        };

        GLsizei m_vertexCount = 0;
    };

    using Key =
        std::weak_ptr<const slicer::geometry::Mesh>;

    QOpenGLShaderProgram m_shaderProgram;

    // Model positions are shared. Face normals are fetched by primitive
    // ID, which restarts at zero for every indexed draw call.
    struct NormalBatch
    {
        QOpenGLBuffer normals{QOpenGLBuffer::VertexBuffer};
        QOpenGLTexture lookup{QOpenGLTexture::TargetBuffer};
        GLsizei indexCount = 0;
        std::size_t indexOffset = 0;
    };

    struct ModelBuffers
    {
        QOpenGLVertexArrayObject vao;
        QOpenGLBuffer positions{QOpenGLBuffer::VertexBuffer};
        QOpenGLBuffer indices{QOpenGLBuffer::IndexBuffer};
        std::vector<std::unique_ptr<NormalBatch>> batches;

        bool initializeBuffers(QOpenGLFunctions_3_3_Core& gl,
            const slicer::render::IndexedRenderMesh& data, bool rgb);
        void draw(QOpenGLFunctions_3_3_Core& gl);
    };

    ModelBuffers m_model;

    std::map<
        Key,
        std::unique_ptr<Buffers>,
        std::owner_less<>
    > m_supportBuffers;

    GLint m_normalLocation = -1;
    GLint m_mvpLocation = -1;
    GLint m_selectedLocation = -1;
};