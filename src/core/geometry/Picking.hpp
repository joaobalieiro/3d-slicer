#pragma once

#include <array>
#include <cstddef>
#include <optional>

#include "Mesh.hpp"
#include "MeshGeometry.hpp"
#include "math/Matrix.hpp"

namespace slicer::geometry
{
    /**
     * @brief Visible portion of a perspective ray in world space.
     *
     * The near endpoint is included. The far endpoint is excluded
     * to match the depth test against a buffer cleared to 1.
     *
     * The direction is normalized before conversion into
     * local object coordinates.
     */
    struct PickRay
    {
        math::Vector3 origin;     ///< Near-plane point in mm.
        math::Vector3 direction;  ///< Unit direction away from the eye.
        double maxDistance;       ///< Distance to the far plane in mm.
    };

    /**
     * @brief Nearest visible intersection with the original mesh.
     *
     * The face index refers to the original indexed geometry,
     * independently of the expanded GPU vertex representation.
     */
    struct PickHit
    {
        std::size_t faceIndex;    ///< Index in Mesh::faces().
        double distance;          ///< World distance from the near point in mm.

        /**
         * @brief Dimensionless barycentric weights in original face order.
         *
         * weights[k] multiplies the local vertex referenced by
         * Mesh::faces()[faceIndex].indices[k]. For a hit returned by
         * pickFace(), the weights are nonnegative and sum to one
         * up to floating-point rounding.
         */
        std::array<double, 3> weights{};

        bool frontFacing = true; ///< False for a visible cutaway back face.
    };

    /**
     * @brief Unprojects an OpenGL cursor position into a world ray.
     *
     * @param x Horizontal NDC coordinate in [-1, 1].
     * @param y Vertical NDC coordinate in [-1, 1], positive upwards.
     * @param view Rigid world-to-camera matrix.
     * @param projection Perspective matrix used by the current frame.
     *
     * @return Unit ray with a positive, possibly infinite depth limit.
     *
     * Uses the OpenGL normalized depth convention:
     * - Near plane: -1.
     * - Far plane: +1.
     *
     * @throws std::invalid_argument for invalid coordinates or matrices.
     * @throws std::domain_error for singular or degenerate projections.
     * @throws std::overflow_error for unrepresentable calculations.
     *
     * Time complexity: O(1).
     * Auxiliary space complexity: O(1).
     */
    PickRay makePickRay(
        double x,
        double y,
        const math::Matrix4& view,
        const math::Matrix4& projection
    );

    /**
     * @brief Finds the nearest visible triangle using Moller-Trumbore.
     *
     * @param mesh Original indexed mesh in local coordinates.
     * @param inverseModel Validated world-to-local affine transformation.
     * @param ray World ray returned by makePickRay().
     * @param tree Optional immutable local acceleration index.
     * @param cut Local plane (nx, ny, nz, d) in model space.
     *        Retain n dot p + d <= 0. Zero disables clipping.
     * @param localBounds Optional cached bounding box of the
     *        original mesh in local coordinates.
     *
     *        When provided, the bounding box must enclose
     *        every triangle of the original geometry.
     *
     *        Passing nullptr disables the initial box test
     *        and preserves the direct intersection algorithm.
     *
     * @return Closest hit or std::nullopt.
     *         Equal distances favor the first face in mesh order.
     *
     * @pre The model preserves winding and has strictly positive scales.
     * @pre The ray has a normalized world-space direction.
     *
     * An active cut makes both sides visible. Otherwise back faces
     * are culled. Degenerate and nearly parallel faces are excluded.
     *
     * The original mesh and transformation remain unchanged.
     *
     * @throws std::invalid_argument for invalid transformation inputs.
     * @throws std::overflow_error for non-finite geometric calculations.
     *
     * Broad-phase rejection uses the cached local bounding
     * box before traversing individual mesh triangles.
     *
     * Time complexity:
     * - O(1) when the bounding box rejects the ray.
     * - O(F) when triangle intersection is required.
     * Auxiliary space complexity: O(1).
     */
    std::optional<PickHit> pickFace(
        const Mesh& mesh,
        const math::Matrix4& inverseModel,
        const PickRay& ray,
        const AABB* localBounds = nullptr,
        std::array<float, 4> cut = {},
        const FaceTree* tree = nullptr
    );
}