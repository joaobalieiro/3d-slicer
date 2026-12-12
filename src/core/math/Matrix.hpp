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