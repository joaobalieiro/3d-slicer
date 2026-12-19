#include "Picking.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace slicer::geometry
{
    namespace
    {
        // Relative determinant tolerance for nearly parallel rays.
        // This threshold is specific to ray-triangle intersection.
        constexpr double PARALLEL_TOLERANCE =
            32.0 * std::numeric_limits<double>::epsilon();

        double checked(double value)
        {
            if (!std::isfinite(value))
            {
                throw std::overflow_error(
                    "Picking calculation exceeded the numeric range."
                );
            }

            return value;
        }
    }

    // =========================================================
    // SCREEN-TO-WORLD UNPROJECTION
    // =========================================================

    PickRay makePickRay(
        double x,
        double y,
        const math::Matrix4& view,
        const math::Matrix4& projection
    )
    {
        if (!std::isfinite(x) ||
            !std::isfinite(y) ||
            std::abs(x) > 1.0 ||
            std::abs(y) > 1.0)
        {
            throw std::invalid_argument(
                "Invalid picking coordinates."
            );
        }

        const auto cameraFromClip =
            math::inverse(projection);

        const auto worldFromCamera =
            math::inverse(view);

        // OpenGL maps the near and far planes to -1 and +1.
        const auto start = math::transformPoint(
            cameraFromClip,
            {x, y, -1}
        );

        const auto end = math::transform(
            cameraFromClip,
            {x, y, 1, 1}
        );

        // The perspective eye is the camera-space origin.
        //
        // Transform the direction separately to avoid subtracting
        // two large world positions near a distant camera.
        const auto direction = math::normalize(
            math::transformDirection(
                worldFromCamera,
                start
            )
        );

        if (!direction || start.z >= 0.0 || end.w < 0.0)
        {
            throw std::domain_error(
                "Invalid perspective ray."
            );
        }

        // A zero homogeneous w represents a far endpoint
        // at infinity.
        double limit =
            std::numeric_limits<double>::infinity();

        if (end.w > 0.0)
        {
            const math::Vector3 farPoint{
                end.x / end.w,
                end.y / end.w,
                end.z / end.w
            };

            if (farPoint.z >= start.z)
            {
                throw std::domain_error(
                    "Invalid picking depth interval."
                );
            }

            limit = checked(
                math::norm(
                    math::subtract(farPoint, start)
                )
            );
        }

        return {
            math::transformPoint(worldFromCamera, start),
            *direction,
            limit
        };
    }

    // =========================================================
    // LOCAL RAY-TRIANGLE INTERSECTION
    // =========================================================

    std::optional<PickHit> pickFace(
        const Mesh& mesh,
        const math::Matrix4& inverseModel,
        const PickRay& ray
    )
    {
        const auto origin = math::transformPoint(
            inverseModel,
            ray.origin
        );

        // Preserve the world-space ray parameter under
        // non-uniform scaling.
        //
        // Normalizing the local direction would change
        // the distance units used by the clipping interval.
        const auto direction = math::transformDirection(
            inverseModel,
            ray.direction
        );

        const double directionLength =
            checked(math::norm(direction));

        const auto& vertices = mesh.vertices();
        const auto& faces = mesh.faces();

        std::optional<PickHit> hit;

        double closest = ray.maxDistance;

        for (std::size_t i = 0; i < faces.size(); ++i)
        {
            const auto& indices = faces[i].indices;

            const auto& a = vertices[indices[0]];

            const auto ab = math::subtract(
                vertices[indices[1]],
                a
            );

            const auto ac = math::subtract(
                vertices[indices[2]],
                a
            );

            // =================================================
            // DETERMINANT AND BACK-FACE CULLING
            // =================================================

            const auto p = math::cross(direction, ac);

            const double det = checked(
                math::dot(ab, p)
            );

            const double threshold = checked(
                PARALLEL_TOLERANCE *
                directionLength *
                math::norm(ab) *
                math::norm(ac)
            );

            // Positive determinants match CCW front faces.
            // Degenerate and nearly parallel triangles
            // are also excluded.
            if (det <= threshold)
            {
                continue;
            }

            // =================================================
            // BARYCENTRIC COORDINATES
            // =================================================

            // Compare barycentric numerators before dividing.
            const auto offset = math::subtract(origin, a);

            const double u = checked(
                math::dot(offset, p)
            );

            if (u < 0.0 || u > det)
            {
                continue;
            }

            const auto q = math::cross(offset, ab);

            const double v = checked(
                math::dot(direction, q)
            );

            if (v < 0.0 || v > det - u)
            {
                continue;
            }

            // =================================================
            // CLOSEST VISIBLE INTERSECTION
            // =================================================

            const double t = checked(
                math::dot(ac, q) / det
            );

            if (t >= 0.0 && t < closest)
            {
                closest = t;

                hit = PickHit{
                    i,
                    t
                };
            }
        }

        return hit;
    }
}