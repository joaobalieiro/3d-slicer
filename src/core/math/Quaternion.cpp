#include "Quaternion.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>

namespace slicer::math
{
    namespace
    {
        // Dimensionless threshold for an unresolved Euler half-angle.
        constexpr double EULER_TOLERANCE =
            16.0 * std::numeric_limits<double>::epsilon();

        double wrapRadians(double angle)
        {
            return std::remainder(angle, 2.0 * std::numbers::pi);
        }
    }

    // =========================================================
    // CONSTRUCTION AND NORMALIZATION
    // =========================================================

    Quaternion::Quaternion(double w, double x, double y, double z)
    {
        if (!std::isfinite(w) || !std::isfinite(x) ||
            !std::isfinite(y) || !std::isfinite(z))
        {
            throw std::invalid_argument(
                "Quaternion components must be finite."
            );
        }

        const double largest = std::max({
            std::abs(w), std::abs(x), std::abs(y), std::abs(z)
        });

        if (largest == 0.0)
        {
            throw std::invalid_argument(
                "A zero quaternion cannot represent a rotation."
            );
        }

        // Divide directly: the reciprocal of a subnormal may overflow.
        // The scaled norm is bounded between 1 and 2.
        w /= largest;
        x /= largest;
        y /= largest;
        z /= largest;

        const double length = std::sqrt(w * w + x * x + y * y + z * z);

        m_w = w / length;
        m_x = x / length;
        m_y = y / length;
        m_z = z / length;
    }

    Quaternion Quaternion::fromAxisAngle(
        const Vector3& axis,
        double angleRadians
    )
    {
        const auto direction = normalize(axis);

        if (!direction || !std::isfinite(angleRadians))
        {
            throw std::invalid_argument(
                "Rotation requires a finite nonzero axis and finite angle."
            );
        }

        const double half = 0.5 * angleRadians;
        const double sine = std::sin(half);

        return {
            std::cos(half),
            direction->x * sine,
            direction->y * sine,
            direction->z * sine
        };
    }

    Quaternion Quaternion::fromEuler(const Vector3& radians)
    {
        const auto x = fromAxisAngle({1, 0, 0}, radians.x);
        const auto y = fromAxisAngle({0, 1, 0}, radians.y);
        const auto z = fromAxisAngle({0, 0, 1}, radians.z);

        return z.compose(y.compose(x));
    }

    // =========================================================
    // ROTATION ALGEBRA
    // =========================================================

    Quaternion Quaternion::compose(const Quaternion& right) const
    {
        const Vector3 u{m_x, m_y, m_z};
        const Vector3 v{right.m_x, right.m_y, right.m_z};

        // The cross product order determines the composition order.
        const Vector3 vector = add(
            add(scale(v, m_w), scale(u, right.m_w)),
            cross(u, v)
        );

        // Construction removes accumulated length drift.
        return {
            m_w * right.m_w - dot(u, v),
            vector.x,
            vector.y,
            vector.z
        };
    }

    Quaternion Quaternion::conjugate() const noexcept
    {
        Quaternion result = *this;

        result.m_x = -m_x;
        result.m_y = -m_y;
        result.m_z = -m_z;

        return result;
    }

    Quaternion Quaternion::inverse() const noexcept
    {
        return conjugate();
    }

    // =========================================================
    // ROTATION CONVERSIONS
    // =========================================================

    Matrix4 Quaternion::toMatrix() const
    {
        const double xx = m_x * m_x;
        const double yy = m_y * m_y;
        const double zz = m_z * m_z;
        const double xy = m_x * m_y;
        const double xz = m_x * m_z;
        const double yz = m_y * m_z;
        const double wx = m_w * m_x;
        const double wy = m_w * m_y;
        const double wz = m_w * m_z;

        Matrix4 result = identity();

        result(0, 0) = 1.0 - 2.0 * (yy + zz);
        result(0, 1) = 2.0 * (xy - wz);
        result(0, 2) = 2.0 * (xz + wy);

        result(1, 0) = 2.0 * (xy + wz);
        result(1, 1) = 1.0 - 2.0 * (xx + zz);
        result(1, 2) = 2.0 * (yz - wx);

        result(2, 0) = 2.0 * (xz - wy);
        result(2, 1) = 2.0 * (yz + wx);
        result(2, 2) = 1.0 - 2.0 * (xx + yy);

        return result;
    }

    Vector3 Quaternion::toEuler() const
    {
        // These pairs encode (X - Z) / 2 and (X + Z) / 2.
        // Their lengths multiply to |cos(Y)|. Near a pole, only
        // one pair loses precision, preserving the coupled angle.
        const double a = m_w + m_y;
        const double b = m_x - m_z;
        const double c = m_w - m_y;
        const double d = m_x + m_z;

        const double positive = std::hypot(a, b);
        const double negative = std::hypot(c, d);

        constexpr double HALF_PI = std::numbers::pi / 2.0;

        if (negative <= EULER_TOLERANCE)
        {
            return {
                0.0,
                HALF_PI,
                wrapRadians(-2.0 * std::atan2(b, a))
            };
        }

        if (positive <= EULER_TOLERANCE)
        {
            return {
                0.0,
                -HALF_PI,
                wrapRadians(2.0 * std::atan2(d, c))
            };
        }

        const double difference = std::atan2(b, a);
        const double sum = std::atan2(d, c);

        const double sineY =
            2.0 * (m_w * m_y - m_x * m_z);

        return {
            wrapRadians(sum + difference),
            std::atan2(sineY, positive * negative),
            wrapRadians(sum - difference)
        };
    }
}