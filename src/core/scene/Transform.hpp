#pragma once

#include "math/Quaternion.hpp"

namespace slicer::scene
{
    /**
     * @brief Maps local mesh coordinates to world coordinates.
     *
     * Uses column vectors and a fixed local pivot c:
     *
     *     M = T(t) * T(c) * R * S * T(-c)
     *
     * The pivot maps to c + t. Construction preserves the original
     * coordinates. The transform owns no mesh or rendering resources.
     *
     * All operations take O(1) time and O(1) auxiliary space.
     */
    class Transform
    {
    public:
        /**
         * @brief Editable pose data, validated by setPose().
         *
         * Translation uses world axes. Scale uses local axes.
         */
        struct Pose
        {
            math::Vector3 translation{};          ///< World offset in mm.
            math::Quaternion rotation{};          ///< Unit orientation.
            math::Vector3 scale{1.0, 1.0, 1.0};   ///< Positive dimensionless factors.
        };

        /**
         * @brief Constructs an identity pose around a local pivot.
         *
         * @param localPivot Pivot in mm, normally the local AABB center.
         * @throws std::invalid_argument if the pivot is non-finite.
         */
        explicit Transform(const math::Vector3& localPivot = {});

        /** @brief Returns a copy suitable for editing or undo history. */
        Pose pose() const noexcept
        {
            return m_pose;
        }

        /** @brief Returns the fixed local pivot in mm. */
        math::Vector3 pivot() const noexcept
        {
            return m_pivot;
        }

        /** @brief Returns the cached local-to-world matrix. */
        const math::Matrix4& modelMatrix() const noexcept
        {
            return m_model;
        }

        /** @brief Returns the cached world-to-local matrix. */
        const math::Matrix4& inverseMatrix() const noexcept
        {
            return m_inverse;
        }

        /**
         * @brief Replaces the pose and both matrices in one update.
         *
         * @param candidate Absolute pose relative to the original mesh.
         * @throws std::invalid_argument for non-finite input or
         *         non-positive scale factors.
         * @throws std::overflow_error for non-finite calculations.
         * @throws std::domain_error if matrix inversion fails validation.
         *
         * A failed update preserves the entire previous state.
         */
        void setPose(const Pose& candidate);

        /**
         * @brief Adds a displacement along world axes.
         *
         * @param delta World displacement in mm.
         * @throws std::invalid_argument if delta is non-finite.
         * @throws std::overflow_error if the sum or a matrix
         *         calculation is non-finite.
         * @throws std::domain_error if inversion fails validation.
         */
        void translateWorld(const math::Vector3& delta);

        /**
         * @brief Rotates about the translated pivot using world axes.
         *
         * @param delta Incremental unit rotation applied on the left.
         * @throws std::overflow_error for non-finite calculations.
         * @throws std::domain_error if inversion fails validation.
         */
        void rotateWorld(const math::Quaternion& delta);

        /** @brief Restores the identity pose and preserves the pivot. */
        void reset();

    private:
        math::Vector3 m_pivot;
        Pose m_pose{};
        math::Matrix4 m_model = math::identity();
        math::Matrix4 m_inverse = math::identity();
    };
}