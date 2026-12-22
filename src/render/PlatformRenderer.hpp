#pragma once

#include "PlatformFrame.hpp"
#include "ReferenceRenderer.hpp"

/**
 * @brief Draws the XY background and the depth-tested positive Z axis.
 *
 * @pre Use on the GUI thread with the owning OpenGL 3.3 Core
 *      context current.
 *
 * Destroy the renderer during viewport context cleanup.
 */
class PlatformRenderer final
{
public:
    /**
     * @brief Initializes the procedural grid and Z-axis resources.
     *
     * @param gl Current context functions.
     * @return True on successful setup.
     */
    bool initialize(
        QOpenGLFunctions_3_3_Core& gl
    );

    /**
     * @brief Draws the plane before opaque geometry, preserving depth.
     *
     * @param gl Current context functions with depth testing enabled.
     * @param frame Validated coefficients for this frame.
     *
     * @pre Initialization succeeded.
     */
    void drawPlane(
        QOpenGLFunctions_3_3_Core& gl,
        const slicer::render::PlatformFrame& frame
    );

    /**
     * @brief Draws the clipped Z segment after opaque geometry.
     *
     * @param gl Current context functions with depth writes enabled.
     * @param zView Unit segment to camera transform.
     * @param projection Perspective used for the mesh.
     *
     * @pre Initialization succeeded.
     */
    void drawZ(
        QOpenGLFunctions_3_3_Core& gl,
        const slicer::math::Matrix4& zView,
        const slicer::math::Matrix4& projection
    );

private:
    QOpenGLShaderProgram m_grid;

    QOpenGLVertexArrayObject m_vao;

    ReferenceRenderer m_z;
};