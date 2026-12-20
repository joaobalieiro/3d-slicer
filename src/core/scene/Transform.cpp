#include "Transform.hpp"

#include <cmath>
#include <stdexcept>

namespace slicer::scene
{
    namespace
    {
        bool isFinite(const math::Vector3& v)
        {
            return std::isfinite(v.x) &&
                   std::isfinite(v.y) &&
                   std::isfinite(v.z);
        }

        math::Vector3 checkedAdd(
            const math::Vector3& a,
            const math::Vector3& b
        )
        {
            const auto result = math::add(a, b);

            if (!isFinite(result))
            {
                throw std::overflow_error(
                    "Transform offset exceeds the finite range."
                );
            }

            return result;
        }
    }

    Transform::Transform(const math::Vector3& localPivot)
        : m_pivot(localPivot)
    {
        if (!isFinite(m_pivot))
        {
            throw std::invalid_argument(
                "Local pivot must be finite."
            );
        }
    }

    // =========================================================
    // ABSOLUTE POSE AND MATRIX VALIDATION
    // =========================================================

    void Transform::setPose(const Pose& candidate)
    {
        const auto& factors = candidate.scale;

        if (!isFinite(candidate.translation) ||
            !isFinite(factors) ||
            factors.x <= 0.0 ||
            factors.y <= 0.0 ||
            factors.z <= 0.0)
        {
            throw std::invalid_argument(
                "Expected finite translation and finite positive scales."
            );
        }

        auto model = math::multiply(
            candidate.rotation.toMatrix(),
            math::scaling(factors)
        );

        // For A = R * S, the affine offset is t + (c - A * c).
        // Group the pivot terms first so a large pivot does not
        // absorb a small translation when A is the identity.
        const auto mapped = math::transformDirection(
            model,
            m_pivot
        );

        const auto offset = checkedAdd(
            candidate.translation,
            math::subtract(m_pivot, mapped)
        );

        model(0, 3) = offset.x;
        model(1, 3) = offset.y;
        model(2, 3) = offset.z;

        // Finish every potentially throwing operation before
        // replacing the pose and its two cached matrices.
        const auto inverse = math::inverse(model);

        m_pose = candidate;
        m_model = model;
        m_inverse = inverse;
    }

    // =========================================================
    // WORLD-SPACE INCREMENTS AND RESET
    // =========================================================

    void Transform::translateWorld(const math::Vector3& delta)
    {
        if (!isFinite(delta))
        {
            throw std::invalid_argument(
                "Displacement must be finite."
            );
        }

        Pose next = m_pose;

        next.translation = checkedAdd(
            next.translation,
            delta
        );

        setPose(next);
    }

    void Transform::rotateWorld(const math::Quaternion& delta)
    {
        Pose next = m_pose;

        next.rotation = delta.compose(next.rotation);

        setPose(next);
    }

    void Transform::reset()
    {
        setPose(Pose{});
    }
}