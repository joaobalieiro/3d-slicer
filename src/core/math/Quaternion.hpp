#pragma once

#include "Matrix.hpp"

namespace slicer::math
{
    /**
     * @brief Represents an active, right-handed 3D rotation.
     *
     * Components are dimensionless and stored in scalar-first order
     * (w, x, y, z). Both q and -q represent the same orientation.
     * Construction and composition preserve unit length up to roundoff.
     *
     * All operations use constant time and constant auxiliary space.
     */
    class Quaternion
    {
    public:
        /** @brief Constructs the identity rotation. */
        Quaternion() = default;

        /**
         * @brief Normalizes four finite components into a rotation.
         *
         * @param w Scalar component.
         * @param x Vector component along X.
         * @param y Vector component along Y.
         * @param z Vector component along Z.
         *
         * @throws std::invalid_argument if any component is non-finite
         *         or all four components are zero.
         */
        Quaternion(double w, double x, double y, double z);

        /**
         * @brief Constructs a rotation using the right-hand rule.
         *
         * @param axis Nonzero direction, normalized internally.
         * @param angleRadians Signed angle in radians.
         * @return Unit quaternion representing the rotation.
         *
         * @throws std::invalid_argument for a zero axis or non-finite input.
         */
        static Quaternion fromAxisAngle(
            const Vector3& axis,
            double angleRadians
        );

        /**
         * @brief Constructs a rotation about fixed world axes.
         *
         * @param radians X, Y and Z angles in radians.
         * @return Rotation equivalent to Rz(z) * Ry(y) * Rx(x)
         *         acting on column vectors.
         *
         * @throws std::invalid_argument if any angle is non-finite.
         */
        static Quaternion fromEuler(const Vector3& radians);

        /**
         * @brief Composes two rotations using the Hamilton product.
         *
         * @param right Rotation applied first.
         * @return Normalized product (*this) * right.
         *
         * Use delta.compose(current) for a world-axis increment.
         */
        Quaternion compose(const Quaternion& right) const;

        /** @brief Returns the conjugate (w, -x, -y, -z). */
        Quaternion conjugate() const noexcept;

        /** @brief Returns the inverse rotation of this unit quaternion. */
        Quaternion inverse() const noexcept;

        /**
         * @brief Converts the rotation to a homogeneous matrix.
         *
         * @return Dimensionless 4x4 rotation matrix with zero translation
         *         and last row (0, 0, 0, 1).
         */
        Matrix4 toMatrix() const;

        /**
         * @brief Extracts one Euler representation in radians.
         *
         * @return X and Z in [-pi, pi], Y in [-pi/2, pi/2].
         *
         * At gimbal lock, X is set to zero and Z absorbs the coupled
         * rotation. Equivalent orientations may yield different angles.
         * Keep the quaternion as the authoritative orientation.
         */
        Vector3 toEuler() const;

    private:
        double m_w = 1.0;
        double m_x = 0.0;
        double m_y = 0.0;
        double m_z = 0.0;
    };
}