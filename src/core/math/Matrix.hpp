#pragma once

#include <array>
#include <cstddef>

#include "Vector.hpp"

namespace slicer::math
{
    /**
     * @brief Represents a four-dimensional homogeneous vector.
     *
     * In affine transformations:
     * - w = 1 represents a point.
     * - w = 0 represents a direction.
     *
     * After perspective projection, w may have other values.
     */
    struct Vector4
    {
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
        double w = 0.0;
    };

    /**
     * @brief Represents a double-precision 4x4 matrix.
     *
     * Uses column-major storage and column-vector mathematics.
     *
     * The default matrix contains sixteen zero values.
     * Row and column indices range from zero to three.
     */
    class Matrix4
    {
    public:
        Matrix4() = default;

        /**
         * @brief Provides mutable access to a matrix element.
         *
         * @throws std::out_of_range if an index is invalid.
         */
        double& operator()(
            std::size_t row,
            std::size_t column
        );

        /**
         * @brief Returns a matrix element.
         *
         * @throws std::out_of_range if an index is invalid.
         */
        double operator()(
            std::size_t row,
            std::size_t column
        ) const;

        /**
         * @brief Provides read-only access to column-major storage.
         */
        const std::array<double, 16>&
        elements() const noexcept;

    private:
        std::array<double, 16> m_values{};
    };

    /**
     * @brief Constructs the 4x4 identity matrix.
     */
    Matrix4 identity();

    /**
     * @brief Computes the matrix product a * b.
     *
     * With column vectors, b is applied before a.
     *
     * @pre All input elements must be finite.
     * @throws std::overflow_error if a result is non-finite.
     */
    Matrix4 multiply(
        const Matrix4& a,
        const Matrix4& b
    );

    /**
     * @brief Transforms a homogeneous column vector.
     *
     * @return Matrix-vector product, preserving all four
     *         homogeneous components.
     *
     * No perspective division is performed.
     *
     * @pre All input elements and components must be finite.
     * @throws std::overflow_error if a result is non-finite.
     */
    Vector4 transform(
        const Matrix4& matrix,
        const Vector4& vector
    );

    /**
     * @brief Computes the transpose of a 4x4 matrix.
     *
     * Exchanges rows and columns while preserving
     * column-major storage.
     *
     * @param matrix Input matrix.
     * @return Transposed matrix.
     *
     * @throws std::invalid_argument if any input
     *         coefficient is non-finite.
     *
     * Time complexity: O(16).
     * Auxiliary space complexity: O(1).
     */
    Matrix4 transpose(const Matrix4& matrix);

    /**
     * @brief Computes the inverse of a 4x4 matrix.
     *
     * Uses Gauss-Jordan elimination with partial
     * pivoting and double-precision arithmetic.
     *
     * Supports affine and projective transformations.
     * The result is checked using scale-aware residuals
     * for both matrix multiplication orders.
     *
     * @param matrix Input matrix.
     * @return Numerically validated inverse matrix.
     *
     * @throws std::invalid_argument if any input
     *         coefficient is non-finite.
     * @throws std::domain_error if a zero pivot is
     *         encountered or residual validation fails.
     * @throws std::overflow_error if an intermediate
     *         result is non-finite.
     *
     * No absolute geometric tolerance is imposed on
     * pivot magnitudes.
     *
     * Successful residual validation does not guarantee
     * accurate inversion of ill-conditioned matrices.
     * Intermediate numerical limitations may prevent
     * inversion of otherwise nonsingular matrices.
     *
     * General time complexity: O(n^3).
     * General auxiliary space complexity: O(n^2).
     * Matrix order is fixed at four.
     */
    Matrix4 inverse(const Matrix4& matrix);

    /**
     * @brief Transforms a three-dimensional point.
     *
     * Constructs a homogeneous vector with w = 1,
     * applies the supplied matrix and performs
     * homogeneous division.
     *
     * @param matrix Affine or projective transformation.
     * @param point Input Cartesian point.
     * @return Cartesian coordinates after transformation
     *         and homogeneous division.
     *
     * Coordinate units depend on the transformation.
     * Affine geometric transformations typically
     * operate in millimeters. Perspective division
     * may produce dimensionless NDC coordinates.
     *
     * @throws std::invalid_argument if any input
     *         component or coefficient is non-finite.
     * @throws std::domain_error if the resulting
     *         homogeneous w component is zero.
     * @throws std::overflow_error if an intermediate
     *         or final result is non-finite.
     *
     * Negative nonzero w values are permitted.
     * Visibility and clipping must be evaluated
     * separately by the caller.
     *
     * Time complexity: O(1).
     * Auxiliary space complexity: O(1).
     */
    Vector3 transformPoint(
        const Matrix4& matrix,
        const Vector3& point
    );

    /**
     * @brief Transforms a three-dimensional direction.
     *
     * Constructs a homogeneous vector with w = 0,
     * ensuring that translation does not affect
     * the direction.
     *
     * @param matrix Affine transformation with
     *        bottom row (0, 0, 0, 1).
     * @param direction Input direction or displacement.
     * @return Transformed direction without normalization.
     *
     * The input vector may have physical units or
     * be dimensionless, depending on its interpretation.
     *
     * @throws std::invalid_argument if the matrix
     *         is not affine or any input is non-finite.
     * @throws std::overflow_error if an intermediate
     *         result is non-finite.
     *
     * Zero directions are permitted.
     * This operation is not a substitute for the
     * inverse-transpose transformation of normals.
     *
     * Time complexity: O(1).
     * Auxiliary space complexity: O(1).
     */
    Vector3 transformDirection(
        const Matrix4& matrix,
        const Vector3& direction
    );

    /**
     * @brief Constructs a translation matrix.
     *
     * @param offset Translation along X, Y and Z in mm.
     *
     * @throws std::invalid_argument if an offset is non-finite.
     */
    Matrix4 translation(const Vector3& offset);

    /**
     * @brief Constructs a scaling matrix.
     *
     * @param factors Dimensionless scaling factors.
     *
     * Negative and zero factors are allowed.
     *
     * @throws std::invalid_argument if a factor is non-finite.
     */
    Matrix4 scaling(const Vector3& factors);

    /**
     * @brief Constructs a right-handed rotation about X.
     *
     * @param angleRadians Rotation angle in radians.
     *
     * @throws std::invalid_argument if the angle is non-finite.
     */
    Matrix4 rotationX(double angleRadians);

    /**
     * @brief Constructs a right-handed rotation about Y.
     *
     * @param angleRadians Rotation angle in radians.
     *
     * @throws std::invalid_argument if the angle is non-finite.
     */
    Matrix4 rotationY(double angleRadians);

    /**
     * @brief Constructs a right-handed rotation about Z.
     *
     * @param angleRadians Rotation angle in radians.
     *
     * @throws std::invalid_argument if the angle is non-finite.
     */
    Matrix4 rotationZ(double angleRadians);

    /**
     * @brief Constructs a right-handed view matrix.
     *
     * @param eye Camera position in world coordinates (mm).
     * @param target Observed position in world coordinates (mm).
     * @param up Reference up direction (dimensionless).
     *
     * The camera looks along its negative local Z axis.
     * The up direction does not need to be normalized.
     *
     * @throws std::invalid_argument if inputs are non-finite,
     *         eye equals target, up is zero, or the sine
     *         of the angle between forward and up is <= 1e-12.
     *
     * @throws std::overflow_error if an intermediate
     *         displacement or matrix result is non-finite.
     */
    Matrix4 lookAt(
        const Vector3& eye,
        const Vector3& target,
        const Vector3& up
    );

    /**
     * @brief Constructs an OpenGL perspective projection matrix.
     *
     * @param fovYRadians Vertical field of view in radians.
     * @param aspectRatio Viewport width divided by height.
     * @param nearPlane Positive near clipping distance in mm.
     * @param farPlane Positive far clipping distance in mm.
     *
     * Uses a right-handed camera system and an NDC
     * depth range of [-1, 1].
     *
     * @throws std::invalid_argument unless all parameters
     *         are finite and satisfy:
     *         0 < fovYRadians < pi,
     *         aspectRatio > 0,
     *         0 < nearPlane < farPlane.
     *
     * @throws std::overflow_error if a required projection
     *         coefficient is non-finite or a focal scale
     *         rounds to zero.
     */
    Matrix4 perspective(
        double fovYRadians,
        double aspectRatio,
        double nearPlane,
        double farPlane
    );
}