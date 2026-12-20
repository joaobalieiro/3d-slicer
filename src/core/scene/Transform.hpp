#pragma once

#include "math/Quaternion.hpp"

#include <array>
#include <cmath>
#include <stdexcept>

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

    // =========================================================
    // AFFINE TRANSFORMATION EVALUATOR
    // =========================================================

    /**
     * @brief Fixed snapshot of a validated local-to-world
     *        affine transformation.
     *
     * Designed for repeated evaluation of mesh vertices
     * under an unchanged transformation.
     *
     * Matrix coefficients are copied once before traversing
     * the geometry, avoiding repeated validation of the
     * same homogeneous transformation matrix.
     *
     * Only Transform instances can supply the underlying
     * affine matrix, preventing accidental use of perspective
     * projection matrices.
     *
     * Reconstruct the evaluator after any pose change.
     *
     * All calculations preserve double precision.
     *
     * Construction time complexity: O(1).
     * Evaluation time complexity: O(1).
     * Auxiliary space complexity: O(1).
     */
    class AffineMap final
    {
    public:
        /**
         * @brief Captures the current validated model matrix.
         *
         * @param transform Source spatial transformation.
         *
         * The evaluator retains no references to the source
         * transformation or underlying mesh geometry.
         */
        explicit AffineMap(
            const Transform& transform
        ) noexcept
            : m(transform.modelMatrix().elements())
        {
        }

        /**
         * @brief Applies the linear transformation component.
         *
         * @param v Input direction or local coordinate.
         *
         * @return Rotated and scaled vector without the
         *         affine translation component.
         *
         * @throws std::invalid_argument For non-finite input.
         * @throws std::overflow_error For non-finite results.
         */
        [[nodiscard]]
        math::Vector3 direction(
            const math::Vector3& v
        ) const
        {
            return apply(v, false);
        }

        /**
         * @brief Applies the complete affine transformation.
         *
         * @param v Local point coordinates.
         *
         * @return Transformed point including translation
         *         and pivot correction.
         *
         * @throws std::invalid_argument For non-finite input.
         * @throws std::overflow_error For non-finite results.
         */
        [[nodiscard]]
        math::Vector3 point(
            const math::Vector3& v
        ) const
        {
            return apply(v, true);
        }

    private:
        // Column-major matrix storage.
        //
        // Column 0: indices  0,  1,  2,  3.
        // Column 1: indices  4,  5,  6,  7.
        // Column 2: indices  8,  9, 10, 11.
        // Column 3: indices 12, 13, 14, 15.
        std::array<double, 16> m;

        /**
         * @brief Evaluates the affine matrix-vector product.
         *
         * @param v Input vector.
         * @param offset Include the affine translation when true.
         *
         * The homogeneous coordinate is known in advance.
         * No perspective division or fourth-row evaluation
         * is required for validated affine transformations.
         *
         * Input and output finiteness are checked independently.
         */
        math::Vector3 apply(
            const math::Vector3& v,
            bool offset
        ) const
        {
            // =================================================
            // INPUT VALIDATION
            // =================================================

            if (
                !std::isfinite(v.x) ||
                !std::isfinite(v.y) ||
                !std::isfinite(v.z)
            )
            {
                throw std::invalid_argument(
                    "Non-finite input vector."
                );
            }

            // =================================================
            // AFFINE MATRIX-VECTOR PRODUCT
            // =================================================

            const math::Vector3 result{
                m[0] * v.x +
                m[4] * v.y +
                m[8] * v.z +
                (offset ? m[12] : 0.0),

                m[1] * v.x +
                m[5] * v.y +
                m[9] * v.z +
                (offset ? m[13] : 0.0),

                m[2] * v.x +
                m[6] * v.y +
                m[10] * v.z +
                (offset ? m[14] : 0.0)
            };

            // =================================================
            // NUMERICAL VALIDATION
            // =================================================

            if (
                !std::isfinite(result.x) ||
                !std::isfinite(result.y) ||
                !std::isfinite(result.z)
            )
            {
                throw std::overflow_error(
                    "Affine transformation overflow."
                );
            }

            return result;
        }
    };
}