#include "Vector.hpp"

#include <algorithm>
#include <cmath>

namespace slicer::math
{
    double dot(const Vector3& u, const Vector3& v)
    {
        return u.x * v.x
             + u.y * v.y
             + u.z * v.z;
    }

    Vector3 add(const Vector3& u, const Vector3& v)
    {
        return {
            u.x + v.x,
            u.y + v.y,
            u.z + v.z
        };
    }

    Vector3 subtract(const Vector3& u, const Vector3& v)
    {
        return {
            u.x - v.x,
            u.y - v.y,
            u.z - v.z
        };
    }

    Vector3 scale(const Vector3& v, double scalar)
    {
        return {
            v.x * scalar,
            v.y * scalar,
            v.z * scalar
        };
    }

    Vector3 cross(const Vector3& u, const Vector3& v)
    {
        return {
            u.y * v.z - u.z * v.y,
            u.z * v.x - u.x * v.z,
            u.x * v.y - u.y * v.x
        };
    }

    double squaredNorm(const Vector3& v)
    {
        return dot(v, v);
    }

    double norm(const Vector3& v)
    {
        // Avoid unnecessary intermediate overflow and underflow.
        return std::hypot(v.x, v.y, v.z);
    }

    std::optional<Vector3> normalize(const Vector3& v)
    {
        if (!std::isfinite(v.x) ||
            !std::isfinite(v.y) ||
            !std::isfinite(v.z))
        {
            return std::nullopt;
        }

        const double maxComponent = std::max({
            std::abs(v.x),
            std::abs(v.y),
            std::abs(v.z)
        });

        if (maxComponent == 0.0)
        {
            return std::nullopt;
        }

        // Rescale before computing the norm to avoid numerical
        // overflow and underflow for extreme vector magnitudes.
        const Vector3 scaled{
            v.x / maxComponent,
            v.y / maxComponent,
            v.z / maxComponent
        };

        const double length = norm(scaled);

        return scale(scaled, 1.0 / length);
    }
}