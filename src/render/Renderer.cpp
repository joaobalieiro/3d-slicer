#include "Renderer.hpp"
#include "RenderMesh.hpp"

#include <QDebug>

#include <limits>

bool Renderer::initialize(
    QOpenGLFunctions_3_3_Core& gl,
    const slicer::render::RenderMesh& data
)
{
    if (!initializeShaders())
    {
        return false;
    }

    m_model.logUpload = true;

    if (!m_model.initializeBuffers(gl, data))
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
    std::array<float, 4> cut
)
{
    Buffers* buffers = &m_model;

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

    gl.glUniform4fv(m_shaderProgram.uniformLocation("uCut"), 1, cut.data());

    // Select the material independently of geometry.
    m_shaderProgram.setUniformValue(
        "uSupport",
        support ? 1 : 0
    );

    {
        QOpenGLVertexArrayObject::Binder vaoBinder(
            &buffers->m_vao
        );

        // Only the cut model needs two-sided rendering.
        const bool restoreCull =
            !support && (cut[0] || cut[1] || cut[2]) &&
            gl.glIsEnabled(GL_CULL_FACE) == GL_TRUE;

        if (restoreCull)
        {
            gl.glDisable(GL_CULL_FACE);
        }

        gl.glDrawArrays(
            GL_TRIANGLES,
            0,
            buffers->m_vertexCount
        );

        if (restoreCull)
        {
            gl.glEnable(GL_CULL_FACE);
        }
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

    m_normalLocation =
        m_shaderProgram.uniformLocation("uNormalMatrix");

    m_mvpLocation =
        m_shaderProgram.uniformLocation("uMVP");

    m_selectedLocation =
        m_shaderProgram.uniformLocation("uSelected");

    if (m_normalLocation < 0 ||
        m_mvpLocation < 0 ||
        m_selectedLocation < 0)
    {
        qCritical() << "Required mesh uniforms are unavailable.";

        return false;
    }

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

    // Avoid logging every temporary support upload.
    if (!logUpload)
    {
        return true;
    }

    qInfo() << "VAO configured successfully.";

    qInfo() << "VBO allocated:"
            << actualVertexBytes << "bytes";

    qInfo() << "Render vertex count:"
            << m_vertexCount;

    qInfo() << "Rendered triangle count:"
            << m_vertexCount / 3;

    qInfo() << "Skipped face count:"
            << data.skippedFaceCount;

    return true;
}