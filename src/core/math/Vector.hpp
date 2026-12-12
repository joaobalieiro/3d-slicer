#pragma once

#include <optional>

namespace slicer::math
{
    /**
     * @brief Represents a vector in three-dimensional Euclidean space.
     *
     * Uses a right-handed Cartesian coordinate system with Z pointing upwards.
     *
     * Units depend on the geometric interpretation:
     * - Positions and displacements: millimeters (mm).
     * - Unnormalized surface normals: mm^2.
     * - Unit directions and normalized surface normals: dimensionless.
     *
     * Double precision is used to reduce numerical errors.
     */
    struct Vector3
    {
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
    };

    /**
     * @brief Computes the Euclidean dot product.
     *
     * @param u First vector.
     * @param v Second vector.
     * @return Scalar product with units equal to the product
     *         of the input units.
     *
     * @pre Both vectors must use the same coordinate system.
     * @pre Components and intermediate results must be finite.
     *
     * The input vectors do not need to be normalized.
     */
    double dot(const Vector3& u, const Vector3& v);

    /**
     * @brief Computes the component-wise sum of two vectors.
     *
     * @param u First vector.
     * @param v Second vector.
     * @return A new vector representing u + v.
     *
     * @pre Compatible units and a common coordinate system.
     * @pre Components and resulting sums must be finite.
     *
     * The result preserves the input units.
     */
    Vector3 add(const Vector3& u, const Vector3& v);

    /**
     * @brief Computes the component-wise difference of two vectors.
     *
     * @param u First vector.
     * @param v Second vector.
     * @return A new vector representing u - v.
     *
     * @pre Compatible units and a common coordinate system.
     * @pre Components and resulting differences must be finite.
     *
     * The difference between two positions represents
     * the displacement from v to u.
     */
    Vector3 subtract(const Vector3& u, const Vector3& v);

    /**
     * @brief Multiplies a vector by a scalar.
     *
     * @param v Input vector.
     * @param scalar Multiplication factor.
     * @return A new vector representing scalar * v.
     *
     * The result has units equal to the product of
     * the scalar and vector units.
     *
     * @pre Inputs and resulting products must be finite.
     */
    Vector3 scale(const Vector3& v, double scalar);

    /**
     * @brief Computes the cross product of two vectors.
     *
     * @param u First vector.
     * @param v Second vector.
     * @return A vector perpendicular to both operands,
     *         or the zero vector for linearly dependent inputs
     *         in exact arithmetic.
     *
     * Follows the right-hand rule.
     * The result has units equal to the product of input units.
     *
     * @pre Both vectors must use the same coordinate system.
     * @pre Components and intermediate results must be finite.
     *
     * No normalization or degeneracy tolerance is applied.
     */
    Vector3 cross(const Vector3& u, const Vector3& v);

    /**
     * @brief Computes the squared Euclidean norm.
     *
     * @param v Input vector.
     * @return Sum of the squared components.
     *
     * The result has squared input units.
     *
     * @pre Components, squared components and their sum
     *      must be finite.
     *
     * Very small squared components may underflow.
     */
    double squaredNorm(const Vector3& v);

    /**
     * @brief Computes the Euclidean norm.
     *
     * @param v Input vector.
     * @return Non-negative vector magnitude.
     *
     * The result preserves the input units.
     * Uses a numerically stable magnitude calculation.
     *
     * @pre Input components must be finite.
     *
     * The result may overflow if the mathematical magnitude
     * exceeds the representable range of double.
     */
    double norm(const Vector3& v);

    /**
     * @brief Computes a unit vector with the same orientation.
     *
     * @param v Input vector.
     * @return A dimensionless unit vector, or std::nullopt
     *         if the input is zero or contains non-finite values.
     *
     * Supports finite nonzero vectors across a wide range
     * of magnitudes without directly squaring large components.
     *
     * No geometric degeneracy tolerance is applied.
     */
    std::optional<Vector3> normalize(const Vector3& v);
}