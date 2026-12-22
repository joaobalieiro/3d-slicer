#include "PlatformRenderer.hpp"

#include <QDebug>
#include <QScopeGuard>

#include <initializer_list>

bool PlatformRenderer::initialize(
    QOpenGLFunctions_3_3_Core& gl
)
{
    if (
        !m_grid.addShaderFromSourceFile(
            QOpenGLShader::Vertex,
            ":/shaders/grid.vert"
        ) ||
        !m_grid.addShaderFromSourceFile(
            QOpenGLShader::Fragment,
            ":/shaders/grid.frag"
        ) ||
        !m_grid.link() ||
        !m_vao.create()
    )
    {
        qCritical()
            << "Grid initialization failed:"
            << m_grid.log();

        return false;
    }

    for (const char* name : {
        "uForward",
        "uHorizontal",
        "uVertical",
        "uEye",
        "uPhase",
        "uPlate",
        "uBlend",
        "uLevels",
        "uPass"
    })
    {
        if (m_grid.uniformLocation(name) < 0)
        {
            qCritical()
                << "Missing grid uniform:"
                << name;

            return false;
        }
    }

    // A static unit segment is mapped to the visible Z interval
    // per frame, avoiding repeated buffer allocations.
    slicer::render::ReferenceGrid line;

    line.bounds = {
        {0, 0, 0},
        {0, 0, 1}
    };

    line.attributes = {
        0, 0, 0,
        59.f / 255, 130.f / 255, 246.f / 255,

        0, 0, 1,
        59.f / 255, 130.f / 255, 246.f / 255
    };

    return m_z.initialize(gl, line);
}

void PlatformRenderer::drawPlane(
    QOpenGLFunctions_3_3_Core& gl,
    const slicer::render::PlatformFrame& f
)
{
    if (!m_grid.bind())
    {
        qCritical()
            << "Grid shader binding failed:"
            << m_grid.log();

        return;
    }

    const auto release = qScopeGuard(
        [this]()
        {
            m_grid.release();
        }
    );

    const auto set =
        [this](const char* name, const auto& v)
    {
        m_grid.setUniformValue(
            name,
            v[0],
            v[1],
            v[2]
        );
    };

    set("uForward", f.forward);
    set("uHorizontal", f.horizontal);
    set("uVertical", f.vertical);
    set("uEye", f.eye);

    m_grid.setUniformValue(
        "uPhase",
        f.phase[0],
        f.phase[1]
    );

    m_grid.setUniformValue(
        "uPlate",
        f.plate[0],
        f.plate[1],
        f.plate[2],
        f.plate[3]
    );

    m_grid.setUniformValue(
        "uBlend",
        f.blend
    );

    m_grid.setUniformValue(
        "uLevels",
        f.levels[0],
        f.levels[1]
    );

    QOpenGLVertexArrayObject::Binder binder(&m_vao);

    // All platform geometry belongs to the visual background.
    // Preserve the depth buffer for printable geometry.
    gl.glDisable(GL_DEPTH_TEST);

    const auto restoreDepth = qScopeGuard(
        [&gl]()
        {
            gl.glEnable(GL_DEPTH_TEST);
        }
    );

    // Pass 0: procedural XY grid and upper bed surface.
    m_grid.setUniformValue("uPass", 0);

    gl.glDrawArrays(
        GL_TRIANGLES,
        0,
        3
    );

    const bool configured =
        f.plate[0] < f.plate[2] &&
        f.plate[1] < f.plate[3];

    if (configured)
    {
        // Pass 1: twelve edges delimiting the build volume.
        m_grid.setUniformValue("uPass", 1);

        gl.glLineWidth(1.0f);

        gl.glDrawArrays(
            GL_LINES,
            0,
            24
        );

        // Pass 2: four side walls and the lower platform face.
        // Back-face culling preserves the upper grid surface.
        m_grid.setUniformValue("uPass", 2);

        gl.glDrawArrays(
            GL_TRIANGLES,
            0,
            30
        );
    }
}

void PlatformRenderer::drawZ(
    QOpenGLFunctions_3_3_Core& gl,
    const slicer::math::Matrix4& zView,
    const slicer::math::Matrix4& projection
)
{
    gl.glDepthMask(GL_FALSE);

    const auto restore = qScopeGuard(
        [&gl]()
        {
            gl.glDepthMask(GL_TRUE);
        }
    );

    m_z.render(
        gl,
        zView,
        projection
    );
}