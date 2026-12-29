#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <optional>

#include "GpuMatrix.hpp"
#include "camera/OrbitCamera.hpp"
#include "scene/ObjectState.hpp"
#include "scene/SupportCollection.hpp"

#include <memory>
#include <stdexcept>
#include <vector>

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

        MeshUniforms world; ///< Meshes already expressed in world mm.
    };

    /**
     * @brief Visible geometry and shared clipping bounds
     *        in world millimeters.
     */
    struct SupportFrame
    {
        struct Draw
        {
            std::shared_ptr<const geometry::Mesh> mesh;
            bool selected;

            scene::SupportId id{};

            bool invalid{};
            bool aboveContact{};
        };

        geometry::AABB bounds;

        std::vector<Draw> draws;

        /**
         * @brief Finds the closest visible committed support.
         *
         * @param ray World-space picking ray.
         * @param model Closest imported model intersection.
         *
         * @return Support ID strictly in front of the model,
         *         or std::nullopt.
         *
         * Temporary previews are excluded from selection.
         * Time is linear in the visible support faces.
         */
        [[nodiscard]] std::optional<scene::SupportId> pick(
            const geometry::PickRay& ray,
            const std::optional<geometry::PickHit>& model
        ) const
        {
            auto best = model
                ? model->distance
                : ray.maxDistance;

            std::optional<scene::SupportId> id;

            for (const auto& draw : draws)
            {
                if (!draw.id)
                {
                    continue;
                }

                // Support geometry is already expressed
                // in world coordinates.
                const auto hit = geometry::pickFace(
                    *draw.mesh,
                    math::identity(),
                    ray
                );

                if (hit && hit->distance < best)
                {
                    best = hit->distance;

                    id = draw.id;
                }
            }

            return id;
        }
    };

    /**
     * @brief Returns drawable geometry in world mm, never permission to save.
     * Reuse cached meshes for collisions. Only the display path may show
     * a constructible body extending beyond the current print volume.
     */
    [[nodiscard]] inline std::shared_ptr<const geometry::Mesh> supportDisplayMesh(
        const scene::Support& item,
        const scene::ObjectState& object,
        const scene::SceneState& scene,
        geometry::AABB* bounds = nullptr)
    {
        const auto result = item.evaluate(object, scene);
        if (result.ready())
        {
            if (bounds)
            {
                *bounds = result.bounds;
            }
            return result.mesh;
        }

        const auto& placement = result.placement;
        if (!placement.axis ||
            (placement.status != scene::BaseStatus::FootOutsidePlate &&
             placement.status != scene::BaseStatus::ContactOutsideVolume &&
             result.status != scene::BodyStatus::OutsideVolume))
        {
            return {};
        }

        try
        {
            auto mesh = std::make_shared<const geometry::Mesh>(
                scene::profiledBody(
                    *placement.axis, item.anchor(), object, item.profile()
                )
            );
            if (bounds)
            {
                *bounds = geometry::boundingBox(*mesh).value();
            }
            return mesh;
        }
        catch (const std::logic_error&)
        {
            return {};
        }
        catch (const std::overflow_error&)
        {
            return {};
        }
    }

    /**
     * @brief Collects drawable supports and an optional
     *        uncommitted preview.
     *
     * @param references Initial world bounds in mm.
     * @param object Current owner, or nullptr for an empty scene.
     * @param scene Current print limits.
     * @param supports Stored definitions.
     * @param preview Temporary definition, or std::nullopt.
     * @param replacing ID temporarily hidden during an edit preview.
     *
     * @return Draws and bounds for the shared camera projection.
     *
     * @throws std::bad_alloc On allocation failure.
     *
     * O(S log S) for cached items. New poses and drafts
     * require the collision checks documented in SupportCollection.
     */
    [[nodiscard]] inline SupportFrame prepareSupportFrame(
        geometry::AABB references,
        const scene::ObjectState* object,
        const scene::SceneState& scene,
        const scene::SupportCollection& supports,
        const std::optional<scene::Support>& preview,
        std::optional<scene::SupportId> replacing = std::nullopt)
    {
        SupportFrame frame{references, {}};

        if (!object)
        {
            return frame;
        }

        using Path = scene::Support::Approach;
        geometry::AABB draftBounds{};
        const auto draft = preview
            ? supportDisplayMesh(*preview, *object, scene, &draftBounds)
            : nullptr;

        for (const auto& [id, item] : supports.items())
        {
            if (draft && replacing == id)
            {
                continue;
            }

            geometry::AABB bounds{};
            if (const auto mesh = supportDisplayMesh(item, *object, scene, &bounds))
            {
                frame.bounds.include(bounds.minimum);
                frame.bounds.include(bounds.maximum);
                const bool invalid = supports.status(id, *object, scene) != Path::Clear;
                frame.draws.push_back({
                    mesh, supports.selected() == id, id, invalid,
                    !invalid && item.evaluate(*object, scene).aboveContact()
                });
            }
        }

        // ID zero excludes the draft from picking and the committed scene.
        if (draft)
        {
            frame.bounds.include(draftBounds.minimum);
            frame.bounds.include(draftBounds.maximum);
            const bool invalid =
                supports.check(*preview, *object, scene, replacing) != Path::Clear;
            frame.draws.push_back({
                draft, false, 0, invalid,
                !invalid && preview->evaluate(*object, scene).aboveContact()
            });
        }

        return frame;
    }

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

        // Support vertices already include the object pose.
        result.world.mvp = toGpuMatrix(
            math::multiply(
                result.projection,
                result.view
            )
        );

        const auto view = toGpuMatrix(result.view);

        for (std::size_t col = 0; col < 3; ++col)
        {
            for (std::size_t row = 0; row < 3; ++row)
            {
                result.world.normal[3 * col + row] =
                    view[4 * col + row];
            }
        }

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