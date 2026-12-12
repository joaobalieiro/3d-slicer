#pragma once

namespace slicer::math
{
    /**
     * @brief Represents a vector in three-dimensional Euclidean space.
     *
     * Uses a right-handed Cartesian coordinate system with Z pointing upwards.
     *
     * Units depend on the geometric interpretation:
     * - Positions and displacements: millimeters (mm).
     * - Unit directions and normalized surface normals: dimensionless.
     *
     * Double precision is used to reduce numerical errors in geometric
     * calculations.
     */
    struct Vector3
    {
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
    };

    /**
     * @brief Computes the Euclidean dot product of two vectors.
     *
     * @param u First three-dimensional vector.
     * @param v Second three-dimensional vector.
     * @return Scalar product of the two vectors.
     *
     * The result has units equal to the product of the input units.
     * For example, two displacement vectors in mm produce a result in mm².
     * Two dimensionless vectors produce a dimensionless result.
     *
     * The input vectors do not need to be normalized.
     */
    double dot(const Vector3& u, const Vector3& v);
}