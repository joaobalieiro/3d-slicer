#include "Renderer.hpp"
#include "RenderMesh.hpp"

#include <QDebug>
#include <QOpenGLContext>

#include <limits>
#include <algorithm>
#include <cstdint>

bool Renderer::initialize(
    QOpenGLFunctions_3_3_Core& gl,
    const slicer::render::IndexedRenderMesh& data
)
{
    const auto* context = QOpenGLContext::currentContext();
    if (!context) return false;
    // Three-component buffer textures are optional on desktop OpenGL 3.3.
    const bool rgb = context->format().majorVersion() >= 4 ||
        context->hasExtension(QByteArrayLiteral("GL_ARB_texture_buffer_object_rgb32"));
    if (!initializeShaders(rgb))
    {
        return false;
    }

    if (!m_model.initializeBuffers(gl, data, rgb))
    {
        return false;
    }

    qInfo() << "Renderer initialized successfully.";

    return true;
}

void Renderer::renderMesh(
    QOpenGLFunctions_3_3_Core& gl,
    const slicer::render::MeshUniforms& uniforms,
    bool selected,
    const std::shared_ptr<const slicer::geometry::Mesh>& support,
    bool invalid,
    std::array<float, 4> cut,
    bool aboveContact
)
{
    Buffers* buffers = nullptr;

    if (!support)
    {
        // The model is drawn once per frame
        // with the OpenGL context current.
        std::erase_if(
            m_supportBuffers,
            [](const auto& entry)
            {
                return entry.first.expired();
            }
        );
    }
    else
    {
        auto it = m_supportBuffers.find(support);

        if (it == m_supportBuffers.end())
        {
            // Respect the actual Qt and OpenGL buffer limits
            // before allocating the expanded CPU attributes.
            const auto data =
                slicer::render::buildRenderMesh(
                    *support,
                    (std::numeric_limits<int>::max)(),
                    (std::numeric_limits<GLsizei>::max)()
                );

            auto gpu = std::make_unique<Buffers>();

            if (!gpu->initializeBuffers(gl, data))
            {
                return;
            }

            it = m_supportBuffers.emplace(
                Key{support},
                std::move(gpu)
            ).first;
        }

        buffers = it->second.get();
    }

    if (!m_shaderProgram.bind())
    {
        qCritical() << "Failed to bind shader program.";
        return;
    }

    // Upload the validated column-major coefficients.
    // The original VBO remains unchanged during object
    // transformations and camera navigation.
    gl.glUniformMatrix3fv(
        m_normalLocation,
        1,
        GL_FALSE,
        uniforms.normal.data()
    );

    gl.glUniformMatrix4fv(
        m_mvpLocation,
        1,
        GL_FALSE,
        uniforms.mvp.data()
    );

    // Selection is independent of mesh geometry,
    // object transformations and camera navigation.
    gl.glUniform1i(
        m_selectedLocation,
        selected ? 1 : 0
    );

    // Collision feedback is independent of selection
    // and does not require a new vertex buffer.
    m_shaderProgram.setUniformValue(
        "uInvalid",
        invalid ? 1 : 0
    );

    m_shaderProgram.setUniformValue("uAboveContact", aboveContact ? 1 : 0);

    gl.glUniform4fv(m_shaderProgram.uniformLocation("uCut"), 1, cut.data());

    // Select the material independently of geometry.
    m_shaderProgram.setUniformValue(
        "uSupport",
        support ? 1 : 0
    );

    if (buffers)
    {
        QOpenGLVertexArrayObject::Binder binder(&buffers->m_vao);
        gl.glDrawArrays(GL_TRIANGLES, 0, buffers->m_vertexCount);
    }
    else
    {
        const bool restoreCull = (cut[0] || cut[1] || cut[2]) &&
                                 gl.glIsEnabled(GL_CULL_FACE) == GL_TRUE;
        if (restoreCull) gl.glDisable(GL_CULL_FACE);
        m_model.draw(gl);
        if (restoreCull) gl.glEnable(GL_CULL_FACE);
    }

    m_shaderProgram.release();

    const GLenum error = gl.glGetError();

    if (error != GL_NO_ERROR)
    {
        qCritical() << "OpenGL rendering error:" << error;
    }
}

bool Renderer::initializeShaders(bool rgb)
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

    m_normalLocation =
        m_shaderProgram.uniformLocation("uNormalMatrix");

    m_mvpLocation =
        m_shaderProgram.uniformLocation("uMVP");

    m_selectedLocation =
        m_shaderProgram.uniformLocation("uSelected");

    const auto sampler = m_shaderProgram.uniformLocation("uFaceNormals");
    const auto rgbLocation = m_shaderProgram.uniformLocation("uRgbNormals");
    if (sampler < 0 || rgbLocation < 0 || m_normalLocation < 0 ||
        m_mvpLocation < 0 ||
        m_selectedLocation < 0)
    {
        qCritical() << "Required mesh uniforms are unavailable.";

        return false;
    }

    if (!m_shaderProgram.bind()) return false;
    m_shaderProgram.setUniformValue(sampler, 0);
    m_shaderProgram.setUniformValue(rgbLocation, rgb ? 1 : 0);
    m_shaderProgram.release();

    qInfo() << "Shader program linked successfully.";

    qInfo() << "Matrix uniforms located successfully.";

    return true;
}

bool Renderer::Buffers::initializeBuffers(
    QOpenGLFunctions_3_3_Core& gl,
    const slicer::render::RenderMesh& data
)
{
    using slicer::render::RenderMesh;

    // Validate the layout before using a buffer supplied by another stage.
    if (data.vertexCount() == 0 ||
        data.attributes.size() % RenderMesh::componentsPerTriangle != 0)
    {
        qCritical() << "Expected complete renderable triangles.";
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

    return true;
}

namespace
{
    // A buffer texture binding belongs to a texture unit. Restore both states
    // so the Qt UI, platform and grid can continue to use their own textures.
    class TextureScope final
    {
    public:
        explicit TextureScope(QOpenGLFunctions_3_3_Core& gl) : g(gl)
        {
            g.glGetIntegerv(GL_ACTIVE_TEXTURE, &unit);
            g.glActiveTexture(GL_TEXTURE0);
            g.glGetIntegerv(GL_TEXTURE_BINDING_BUFFER, &binding);
        }
        ~TextureScope()
        {
            g.glBindTexture(GL_TEXTURE_BUFFER, static_cast<GLuint>(binding));
            g.glActiveTexture(static_cast<GLenum>(unit));
        }
    private:
        QOpenGLFunctions_3_3_Core& g;
        GLint unit = GL_TEXTURE0;
        GLint binding = 0;
    };

    // Use the native pointer-sized byte count. QOpenGLBuffer::allocate
    // accepts only an int, which can reject otherwise valid large meshes.
    template<class T>
    bool uploadArray(QOpenGLFunctions_3_3_Core& gl, QOpenGLBuffer& buffer,
                     GLenum target, const T* src, std::size_t count)
    {
        const auto maximum = static_cast<std::size_t>(
            (std::numeric_limits<GLsizeiptr>::max)());
        if (count == 0 || count > maximum / sizeof(T) ||
            !buffer.create() || !buffer.bind()) return false;
        const auto bytes = static_cast<GLsizeiptr>(count * sizeof(T));
        gl.glBufferData(target, bytes, src, GL_STATIC_DRAW);
        GLint64 actual = 0;
        gl.glGetBufferParameteri64v(target, GL_BUFFER_SIZE, &actual);
        if (target == GL_ARRAY_BUFFER) buffer.release();
        // Keep the element binding in the VAO.
        return gl.glGetError() == GL_NO_ERROR && actual == bytes;
    }
}

bool Renderer::ModelBuffers::initializeBuffers(
    QOpenGLFunctions_3_3_Core& gl, const slicer::render::IndexedRenderMesh& data, bool rgb)
{
    using namespace slicer::render;
    if (data.positions.empty() || data.triangles.empty() ||
        data.triangles.size() != data.normals.size()) return false;

    // Never submit an out-of-bounds vertex fetch, even for a malformed upload.
    for (const auto& t : data.triangles)
    {
        if (t[0] >= data.positions.size() || t[1] >= data.positions.size() ||
            t[2] >= data.positions.size())
        {
            qCritical() << "Invalid model position index.";
            return false;
        }
    }

    GLint texels = 0;
    gl.glGetIntegerv(GL_MAX_TEXTURE_BUFFER_SIZE, &texels);
    if (texels <= 0 || !vao.create()) return false;
    const auto faceLimit = static_cast<std::size_t>(texels) / (rgb ? 1u : 3u);
    if (faceLimit == 0) return false;
    TextureScope textureScope(gl);
    QOpenGLVertexArrayObject::Binder binder(&vao);
    if (!uploadArray(gl, positions, GL_ARRAY_BUFFER,
                     data.positions.data(), data.positions.size()) ||
        !uploadArray(gl, indices, GL_ELEMENT_ARRAY_BUFFER,
                     data.triangles.data(), data.triangles.size()))
    {
        qCritical() << "Failed to allocate indexed model buffers.";
        return false;
    }

    if (!positions.bind()) return false;
    gl.glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE,
        static_cast<GLsizei>(sizeof(IndexedRenderMesh::Triple)), nullptr);
    gl.glEnableVertexAttribArray(0);
    positions.release();

    // Use one RGB texel or three R texels per normal with identical storage.
    // Split only between faces, keeping indices and normals in sync.
    for (std::size_t first = 0; first < data.triangles.size();)
    {
        const auto count = drawBatchSize(data.triangles.size() - first,
            faceLimit,
            static_cast<std::size_t>((std::numeric_limits<GLsizei>::max)()));
        auto batch = std::make_unique<NormalBatch>();
        if (!uploadArray(gl, batch->normals, GL_ARRAY_BUFFER,
                         data.normals.data() + first, count) || !batch->lookup.create())
        {
            qCritical() << "Failed to allocate face normals.";
            return false;
        }
        gl.glBindTexture(GL_TEXTURE_BUFFER, batch->lookup.textureId());
        gl.glTexBuffer(GL_TEXTURE_BUFFER, rgb ? GL_RGB32F : GL_R32F,
                       batch->normals.bufferId());
        const auto error = gl.glGetError();
        if (error != GL_NO_ERROR)
        {
            qCritical() << "Failed to bind indexed face normals:" << error;
            return false;
        }
        batch->indexCount = static_cast<GLsizei>(3 * count);
        batch->indexOffset = first * sizeof(IndexedRenderMesh::Face);
        batches.push_back(std::move(batch));
        first += count;
    }
    qInfo() << "Indexed display positions:" << data.positions.size();
    qInfo() << "Model GPU payload:" << data.byteCount() << "bytes";
    qInfo() << "Face normal format:" << (rgb ? "RGB32F" : "3 x R32F");
    qInfo() << "Draw batches:" << batches.size();
    qInfo() << "Render vertex count:" << data.vertexCount();
    qInfo() << "Rendered triangle count:" << data.triangles.size();
    qInfo() << "Skipped face count:" << data.skippedFaceCount;
    return true;
}

void Renderer::ModelBuffers::draw(QOpenGLFunctions_3_3_Core& gl)
{
    TextureScope scope(gl);
    QOpenGLVertexArrayObject::Binder binder(&vao);
    const bool restart = gl.glIsEnabled(GL_PRIMITIVE_RESTART) == GL_TRUE;
    if (restart) gl.glDisable(GL_PRIMITIVE_RESTART);
    for (const auto& batch : batches)
    {
        gl.glBindTexture(GL_TEXTURE_BUFFER, batch->lookup.textureId());
        gl.glDrawElements(GL_TRIANGLES, batch->indexCount, GL_UNSIGNED_INT,
            reinterpret_cast<const void*>(batch->indexOffset));
    }
    if (restart) gl.glEnable(GL_PRIMITIVE_RESTART);
}