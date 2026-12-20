#pragma once

#include <cstddef>
#include <optional>

#include "Mesh.hpp"

namespace slicer::geometry
{
    /**
     * @brief Computes the unnormalized normal of a triangular face.
     *
     * @param mesh Mesh containing the face.
     * @param faceIndex Index of the triangular face.
     *
     * @return Cross product of the two edges originating
     *         from the first vertex, expressed in mm^2.
     *
     * The result follows the original face winding.
     * Its magnitude equals twice the triangle area
     * in exact arithmetic.
     *
     * A zero cross product is returned without correction.
     * No geometric degeneracy tolerance is applied.
     *
     * @throws std::out_of_range if the face index is invalid.
     * @throws std::overflow_error if an intermediate
     *         edge or cross product is non-finite.
     *
     * Time complexity: O(1).
     * Auxiliary space complexity: O(1).
     */
    math::Vector3 faceNormalVector(
        const Mesh& mesh,
        std::size_t faceIndex
    );

    /**
     * @brief Computes the unit normal of a triangular face.
     *
     * @param mesh Mesh containing the face.
     * @param faceIndex Index of the triangular face.
     *
     * @return A dimensionless unit normal following the
     *         face winding, or std::nullopt if the computed
     *         cross product is zero.
     *
     * No geometric degeneracy tolerance is applied.
     *
     * @throws std::out_of_range if the face index is invalid.
     * @throws std::overflow_error if an intermediate
     *         edge or cross product is non-finite.
     *
     * Time complexity: O(1).
     * Auxiliary space complexity: O(1).
     */
    std::optional<math::Vector3> faceUnitNormal(
        const Mesh& mesh,
        std::size_t faceIndex
    );

    /**
     * @brief Computes the area of a triangular face.
     *
     * @param mesh Mesh containing the face.
     * @param faceIndex Index of the triangular face.
     * @return Non-negative face area in mm^2.
     *
     * @throws std::out_of_range if the face index is invalid.
     * @throws std::overflow_error if the normal calculation
     *         produces a non-finite result.
     *
     * Degenerate faces with zero computed area return zero.
     *
     * Time complexity: O(1).
     */
    double faceArea(
        const Mesh& mesh,
        std::size_t faceIndex
    );

    /**
     * @brief Computes the sum of all triangular face areas.
     *
     * @param mesh Input triangular mesh.
     * @return Total surface area in mm^2.
     *
     * Duplicate and overlapping faces are counted separately.
     * A mesh without faces returns zero.
     *
     * Uses compensated summation to reduce rounding errors.
     *
     * @throws std::overflow_error if a face calculation
     *         or accumulated area produces a non-finite result.
     *
     * Time complexity: O(F).
     * Auxiliary space complexity: O(1).
     */
    double surfaceArea(const Mesh& mesh);

    /**
     * @brief Represents an axis-aligned bounding box.
     *
     * Both endpoints use the same coordinate frame and millimeters.
     *
     * @pre Both bounds must contain finite coordinates.
     * @pre Each minimum component must be less than
     *      or equal to its corresponding maximum component.
     */
    struct AABB
    {
        math::Vector3 minimum;
        math::Vector3 maximum;

        /**
         * @brief Expands the box to include a point.
         *
         * @param point Position expressed in the same
         *        coordinate frame as the bounding box (mm).
         *
         * @pre The existing bounds must be valid.
         * @pre All point coordinates must be finite.
         *
         * Each component is updated independently,
         * preserving the minimum and maximum coordinates
         * of all previously included points.
         *
         * Time complexity: O(1).
         * Auxiliary space complexity: O(1).
         */
        void include(const math::Vector3& point) noexcept;

        /**
         * @brief Computes the center of the bounding box.
         * @return Center position in mm.
         *
         * This is not necessarily the mesh centroid.
         */
        math::Vector3 center() const noexcept;

        /**
         * @brief Computes the extent along each coordinate axis.
         * @return X, Y and Z dimensions in mm.
         *
         * @throws std::overflow_error if any dimension
         *         is not representable as a finite double.
         */
        math::Vector3 dimensions() const;
    };

    /**
     * @brief Computes the axis-aligned bounding box.
     *
     * @param mesh Input triangular mesh.
     * @return Bounding box containing all stored vertices,
     *         or std::nullopt if the mesh has no vertices.
     *
     * Unreferenced vertices are included.
     *
     * Time complexity: O(V).
     * Auxiliary space complexity: O(1).
     */
    std::optional<AABB> boundingBox(const Mesh& mesh);

    /**
     * @brief Checks whether a face satisfies an area-based
     *        degeneracy criterion.
     *
     * @param mesh Mesh containing the face.
     * @param faceIndex Index of the triangular face.
     * @param areaToleranceMm2 Non-negative area threshold in mm^2.
     *
     * @return True if the computed area is less than
     *         or equal to the supplied threshold.
     *
     * @throws std::invalid_argument if the tolerance is negative
     *         or non-finite.
     * @throws std::out_of_range if the face index is invalid.
     * @throws std::overflow_error if the area calculation fails
     *         due to a non-finite normal.
     *
     * Time complexity: O(1).
     */
    bool isFaceDegenerate(
        const Mesh& mesh,
        std::size_t faceIndex,
        double areaToleranceMm2
    );

    /**
     * @brief Counts faces satisfying the area degeneracy criterion.
     *
     * @param mesh Input triangular mesh.
     * @param areaToleranceMm2 Non-negative area threshold in mm^2.
     * @return Number of faces with area at or below the threshold.
     *
     * @throws std::invalid_argument if the tolerance is negative
     *         or non-finite.
     * @throws std::overflow_error if any face area calculation fails
     *         due to a non-finite normal.
     *
     * The original mesh is preserved.
     *
     * Time complexity: O(F).
     * Auxiliary space complexity: O(1).
     */
    std::size_t countDegenerateFaces(
        const Mesh& mesh,
        double areaToleranceMm2
    );
}