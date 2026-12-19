#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <optional>

#include "GpuMatrix.hpp"
#include "camera/OrbitCamera.hpp"
#include "scene/ObjectState.hpp"

namespace slicer::render
{
    /**
     * @brief Column-major uniforms for a single mesh draw.
     *
     * Positions and normals use independent transformations
     * to support non-uniform object scaling.
     */
    struct MeshUniforms
    {
        std::array<float, 16> mvp{};    ///< Local to clip coordinates.
        std::array<float, 9> normal{};  ///< Local normals to view space.
    };

    /**
     * @brief Camera matrices shared by the mesh and spatial references.
     *
     * Mesh uniforms are present only when an active object exists.
     */
    struct SceneMatrices
    {
        math::Matrix4 view;
        math::Matrix4 projection;
        std::optional<MeshUniforms> mesh;
    };

    /**
     * @brief Prepares a frame without accessing OpenGL resources.
     *
     * @param camera Orbital camera with a rigid view transformation.
     * @param aspect Positive viewport width divided by height.
     * @param references World bounds of the grid and axes in mm.
     * @param object Active or candidate object, or nullptr
     *        for an empty scene.
     *
     * @return Shared camera matrices and optional mesh uniforms.
     *
     * @throws std::invalid_argument for invalid bounds or aspect ratio.
     * @throws std::overflow_error for non-representable calculations
     *         or GPU coefficients outside the finite float range.
     *
     * Float conversion may round coefficients.
     * No mesh vertices are visited.
     *
     * Time complexity: O(1).
     * Auxiliary space complexity: O(1).
     */
    inline SceneMatrices prepareSceneMatrices(
        const camera::OrbitCamera& camera,
        double aspect,
        const geometry::AABB& references,
        const scene::ObjectState* object
    )
    {
        // =====================================================
        // SHARED CLIPPING INTERVAL
        // =====================================================

        // Combine depth intervals separately to avoid introducing
        // artificial corners between the object and the grid.
        auto planes = camera.clippingPlanes(references);

        if (object)
        {
            const auto bounds =
                camera.clippingPlanes(object->worldBounds());

            planes.nearPlane = std::min(
                planes.nearPlane,
                bounds.nearPlane
            );

            planes.farPlane = std::max(
                planes.farPlane,
                bounds.farPlane
            );
        }

        // =====================================================
        // CAMERA MATRICES
        // =====================================================

        SceneMatrices result;

        result.view = camera.viewMatrix();

        result.projection = math::perspective(
            camera.verticalFovRadians(),
            aspect,
            planes.nearPlane,
            planes.farPlane
        );

        // Validate the reference renderer even in an empty scene.
        (void)toGpuMatrix(
            math::multiply(
                result.projection,
                result.view
            )
        );

        if (!object)
        {
            return result;
        }

        // =====================================================
        // MODEL-VIEW-PROJECTION MATRIX
        // =====================================================

        const auto& transform = object->transform();

        auto& mesh = result.mesh.emplace();

        const auto modelView = math::multiply(
            result.view,
            transform.modelMatrix()
        );

        mesh.mvp = toGpuMatrix(
            math::multiply(
                result.projection,
                modelView
            )
        );

        // =====================================================
        // INVERSE-TRANSPOSE NORMAL MATRIX
        // =====================================================

        // For a rigid view, N = V_linear * transpose(M_linear^-1).
        //
        // Extract only the linear blocks to exclude both
        // translations from the normal transformation.
        //
        // Reuse the validated inverse cached by Transform.
        math::Matrix4 rotation;
        math::Matrix4 inverseTranspose;

        const auto& inverse = transform.inverseMatrix();

        for (std::size_t row = 0; row < 3; ++row)
        {
            for (std::size_t column = 0; column < 3; ++column)
            {
                rotation(row, column) =
                    result.view(row, column);

                inverseTranspose(row, column) =
                    inverse(column, row);
            }
        }

        const auto normal = toGpuMatrix(
            math::multiply(
                rotation,
                inverseTranspose
            )
        );

        // Pack the upper 3x3 block in GLSL column-major order.
        for (std::size_t column = 0; column < 3; ++column)
        {
            for (std::size_t row = 0; row < 3; ++row)
            {
                mesh.normal[3 * column + row] =
                    normal[4 * column + row];
            }
        }

        return result;
    }
}