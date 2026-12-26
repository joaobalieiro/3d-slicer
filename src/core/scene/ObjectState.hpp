#pragma once

#include <memory>
#include <optional>
#include <vector>

#include "Transform.hpp"
#include "geometry/MeshGeometry.hpp"

namespace slicer::scene
{
    /**
     * @brief Couples a pose and tight world bounds to an immutable mesh.
     *
     * The mesh is borrowed and must remain alive, at a stable address,
     * with unchanged geometry throughout the lifetime of this state.
     *
     * All coordinates and lengths are expressed in millimeters.
     *
     * The local bounding box describes the original imported geometry.
     * The world bounding box describes the current transformed geometry.
     *
     * Copies and accessors have constant cost. A membership mask is
     * shared only when the mesh contains unreferenced vertices.
     */
    class ObjectState
    {
    public:
        /**
         * @brief Session identity of one object and its immutable mesh.
         *
         * Pose copies share this token. Reimporting a mesh or changing
         * its topology requires a newly constructed ObjectState.
         */
        struct Identity final {};

        /** @return Shared identity without ownership of the mesh. */
        [[nodiscard]] std::shared_ptr<const Identity> identity() const noexcept
        {
            return m_identity;
        }

        /** @return Borrowed original geometry in local millimeters. */
        [[nodiscard]] const geometry::Mesh& mesh() const noexcept
        {
            return m_mesh;
        }

        /** @return Borrowed local index or nullptr for a direct scan. O(1). */
        [[nodiscard]] const geometry::FaceTree* faceTree() const noexcept
        {
            return m_tree.get();
        }

        /**
         * @return Local surface bounds in mm or no value without faces.
         * Excludes unreferenced positions from cut slider endpoints. O(1).
         */
        [[nodiscard]] std::optional<geometry::AABB> localSurfaceBounds() const noexcept
        {
            if (m_mesh.faceCount() == 0) return std::nullopt;
            return m_referenced ? m_surfaceLocal : m_local;
        }

        /** @return Cached bounds of all local vertices in millimeters. */
        [[nodiscard]] const geometry::AABB& localBounds() const noexcept
        {
            return m_local;
        }

        /**
         * @brief Creates an identity pose around the local AABB center.
         *
         * @param mesh Original indexed geometry.
         * @param localBounds Cached bounds of all stored vertices.
         *
         * @pre localBounds describes this mesh, including unused vertices.
         *
         * @throws std::invalid_argument for an empty mesh, non-finite
         *         coordinates or inverted bounds.
         * @throws std::overflow_error for unrepresentable dimensions.
         *
         * Construction takes expected O(V + F log F) time and O(V + F)
         * storage. Pose copies share the immutable acceleration structure.
         */
        ObjectState(
            const geometry::Mesh& mesh,
            const geometry::AABB& localBounds
        );

        // Prevent accidental binding to a temporary mesh.
        ObjectState(
            const geometry::Mesh&&,
            const geometry::AABB&
        ) = delete;

        /**
         * @brief Returns the validated object transformation.
         *
         * @return Read-only access to the pose and both
         *         cached transformation matrices.
         *
         * Transformations must be submitted through setPose()
         * to maintain consistency with the world bounding box.
         */
        const Transform& transform() const noexcept
        {
            return m_transform;
        }

        /**
         * @brief Returns the tight world-space bounding box.
         *
         * @return Cached axis-aligned bounds in millimeters,
         *         including unreferenced mesh vertices.
         *
         * Time complexity: O(1).
         */
        const geometry::AABB& worldBounds() const noexcept
        {
            return m_world;
        }

        /**
         * @brief Tight world bounds of vertices referenced by faces.
         * @return Empty for a mesh without faces. Unlike worldBounds(),
         *         unused OBJ vertices cannot trigger a print warning.
         */
        [[nodiscard]] std::optional<geometry::AABB> surfaceBounds() const noexcept
        {
            if (m_mesh.faceCount() == 0)
            {
                return std::nullopt;
            }

            return m_referenced ? m_surfaceWorld : m_world;
        }

        /**
         * @brief Validates and commits a pose and its world bounds together.
         *
         * @param pose Absolute pose relative to the imported geometry.
         *
         * @throws std::invalid_argument for invalid pose components.
         * @throws std::domain_error if matrix inversion fails validation.
         * @throws std::overflow_error for non-finite calculations
         *         or unrepresentable bounding box dimensions.
         *
         * Any failure preserves the previous pose and both cached boxes.
         *
         * Time complexity:
         * - O(1) for pure translation.
         * - O(V) when the linear transformation changes.
         *
         * Auxiliary space complexity: O(1).
         *
         * The original mesh is never copied or modified.
         */
        void setPose(const Transform::Pose& pose);

        /**
         * @brief Restores the original pose and bounding box.
         *
         * Preserves the local pivot and imported geometry.
         *
         * Time complexity: O(1).
         * Auxiliary space complexity: O(1).
         */
        void reset();

    private:
        const std::shared_ptr<const Identity> m_identity =
            std::make_shared<const Identity>();

        std::shared_ptr<const geometry::FaceTree> m_tree;

        // Non-owning reference to the original indexed geometry.
        const geometry::Mesh& m_mesh;

        // Original bounds in local coordinates.
        geometry::AABB m_local;

        // Validated pose and transformation matrices.
        Transform m_transform;

        // Bounds after scaling and rotation, excluding
        // the complete affine translation component.
        geometry::AABB m_linear;

        // Final bounds in world coordinates.
        geometry::AABB m_world;

        // Only used when face membership differs from the full vertex set.
        // Sharing immutable data keeps a tentative viewport pose cheap.
        std::shared_ptr<const std::vector<unsigned char>> m_referenced;
        geometry::AABB m_surfaceLocal{};
        geometry::AABB m_surfaceLinear{};
        geometry::AABB m_surfaceWorld{};
    };
}