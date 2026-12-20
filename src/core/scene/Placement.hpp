#pragma once

#include "Transform.hpp"
#include "geometry/Mesh.hpp"

#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>

namespace slicer::scene
{
    /**
     * @brief Supported world-space placement operations.
     *
     * Placement operations preserve the original mesh,
     * orientation, local pivot and scale factors.
     */
    enum class Placement
    {
        // Align the center of the projected XY bounding
        // rectangle with the world origin.
        CenterXY,

        // Align the lowest transformed mesh vertex
        // with the horizontal printing plane.
        DropToBed
    };

    /**
     * @brief Computes a placement without modifying
     *        the active object.
     *
     * @param mesh Original indexed mesh in local coordinates.
     * @param transform Current transformation, including
     *        its original local pivot.
     * @param action Requested world-space alignment.
     *
     * @return Candidate pose preserving orientation
     *         and local scale.
     *
     * Only vertices referenced by mesh triangles participate
     * in the calculation. Unreferenced vertices cannot alter
     * the resulting placement.
     *
     * Evaluates transformed mesh geometry directly to avoid
     * conservative bounds introduced by rotating a local
     * axis-aligned bounding box.
     *
     * @throws std::invalid_argument For empty geometry
     *         or unsupported placement operations.
     * @throws std::overflow_error For non-finite coordinates.
     * @throws std::out_of_range For invalid vertex indices.
     *
     * Transformation validation exceptions may propagate.
     *
     * Time complexity: O(F).
     * Auxiliary space complexity: O(1).
     */
    [[nodiscard]]
    inline Transform::Pose makePlacementPose(
        const geometry::Mesh& mesh,
        const Transform& transform,
        Placement action
    )
    {
        // =====================================================
        // INPUT VALIDATION
        // =====================================================

        if (mesh.faces().empty())
        {
            throw std::invalid_argument(
                "No triangles to place."
            );
        }

        // =====================================================
        // REFERENCE TRANSFORMATION
        // =====================================================

        // Preserve rotation, scale and the original pivot.
        // Remove translation only from the temporary reference
        // transformation used for geometric measurements.
        //
        // Computing an absolute placement avoids accumulating
        // displacement errors across repeated operations.

        auto pose = transform.pose();

        auto reference = transform;

        auto base = pose;

        base.translation = {};

        reference.setPose(base);

        // Capture the validated reference transformation
        // once before traversing the indexed surface.
        //
        // Reuse the same affine coefficients for every
        // vertex participating in the placement operation.
        const AffineMap map(reference);

        const auto& vertices =
            mesh.vertices();

        // =====================================================
        // TRANSFORMED GEOMETRIC EXTREMA
        // =====================================================

        constexpr double inf =
            std::numeric_limits<double>::infinity();

        double minX = inf;
        double maxX = -inf;

        double minY = inf;
        double maxY = -inf;

        double minZ = inf;

        // Traverse only the indexed surface geometry.
        //
        // No temporary vertex buffer is allocated and
        // the original mesh remains immutable.
        for (const auto& face : mesh.faces())
        {
            for (const auto index : face.indices)
            {
                // AffineMap validates both input and output
                // coordinates during transformation.
                //
                // Retain bounds-checked index access for
                // defensive mesh integrity validation.
                const auto p = map.point(
                    vertices.at(index)
                );

                if (p.x < minX)
                {
                    minX = p.x;
                }

                if (p.x > maxX)
                {
                    maxX = p.x;
                }

                if (p.y < minY)
                {
                    minY = p.y;
                }

                if (p.y > maxY)
                {
                    maxY = p.y;
                }

                if (p.z < minZ)
                {
                    minZ = p.z;
                }
            }
        }

        // =====================================================
        // ABSOLUTE WORLD-SPACE PLACEMENT
        // =====================================================

        switch (action)
        {
            case Placement::CenterXY:
            {
                // std::midpoint avoids unnecessary overflow
                // when averaging extreme coordinate values.
                pose.translation.x =
                    -std::midpoint(minX, maxX);

                pose.translation.y =
                    -std::midpoint(minY, maxY);

                // Preserve the current vertical position.
                break;
            }

            case Placement::DropToBed:
            {
                // The minimum of a linear coordinate over
                // a triangle occurs at one of its vertices.
                //
                // Align the lowest surface point with Z = 0.
                pose.translation.z = -minZ;

                // Preserve the horizontal position.
                break;
            }

            default:
            {
                throw std::invalid_argument(
                    "Unknown placement."
                );
            }
        }

        return pose;
    }
}