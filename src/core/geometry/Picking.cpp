#include "Picking.hpp"

#include <algorithm>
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

        // =====================================================
        // BROAD-PHASE RAY-AABB INTERSECTION
        // =====================================================

        /**
         * @brief Conservatively tests a ray against the three
         *        coordinate intervals of a local bounding box.
         *
         * @param box Cached local mesh bounding box.
         * @param origin Ray origin in local coordinates.
         * @param direction Unnormalized local ray direction.
         * @param limit Maximum visible world-space ray distance.
         *
         * @return False when the ray definitely misses the box.
         *         True when triangle intersection may be required.
         *
         * Uses the slab intersection method to progressively
         * restrict the valid interval of the ray parameter.
         *
         * The local ray direction must retain its original
         * magnitude after inverse model transformation.
         * This preserves the world-space clipping parameter
         * under non-uniform object scaling.
         *
         * Boundary contact and zero-thickness bounding boxes
         * remain eligible for exact triangle intersection.
         *
         * Numerical uncertainty favors additional triangle
         * testing instead of premature geometric rejection.
         *
         * Time complexity: O(1).
         * Auxiliary space complexity: O(1).
         */
        bool mayIntersectBounds(
            const AABB& box,
            const math::Vector3& origin,
            const math::Vector3& direction,
            double limit
        )
        {
            // Initially restrict the ray to its visible
            // interval between the near and far planes.
            double enter = 0.0;

            double exit = limit;

            // =================================================
            // SINGLE-AXIS SLAB INTERSECTION
            // =================================================

            const auto clip = [&](
                double o,
                double d,
                double lo,
                double hi
            )
            {
                // Expand each slab proportionally to the
                // magnitude of its local coordinates.
                //
                // This reduces false rejections caused by
                // floating-point rounding near boundaries.
                const double scale = std::max({
                    std::abs(o),
                    std::abs(lo),
                    std::abs(hi)
                });

                const double pad =
                    64.0 *
                    std::numeric_limits<double>::epsilon() *
                    scale;

                lo -= pad;
                hi += pad;

                // A parallel ray intersects this slab only
                // when its origin belongs to the interval.
                //
                // Do not replace this comparison with an
                // arbitrary absolute direction tolerance.
                // Very small nonzero components may still
                // produce valid distant intersections.
                if (d == 0.0)
                {
                    return o >= lo && o <= hi;
                }

                // Compute the ray parameters associated
                // with the two parallel bounding planes.
                const double a = (lo - o) / d;

                const double b = (hi - o) / d;

                // An unrepresentable interval cannot safely
                // establish a geometric rejection.
                //
                // Ignore this slab and preserve the existing
                // interval for subsequent validation.
                if (
                    !std::isfinite(a) ||
                    !std::isfinite(b)
                )
                {
                    return true;
                }

                // Account for positive and negative ray
                // directions without changing ray orientation.
                enter = std::max(
                    enter,
                    std::min(a, b)
                );

                exit = std::min(
                    exit,
                    std::max(a, b)
                );

                // Preserve tangential contact and planar
                // bounding boxes with zero thickness.
                return enter <= exit;
            };

            // =================================================
            // THREE-AXIS INTERVAL INTERSECTION
            // =================================================

            const auto& low = box.minimum;

            const auto& high = box.maximum;

            // Short-circuit evaluation avoids processing
            // additional axes after a definitive rejection.
            return
                clip(
                    origin.x,
                    direction.x,
                    low.x,
                    high.x
                ) &&
                clip(
                    origin.y,
                    direction.y,
                    low.y,
                    high.y
                ) &&
                clip(
                    origin.z,
                    direction.z,
                    low.z,
                    high.z
                );
        }

        // =====================================================
        // NUMERICAL RESULT VALIDATION
        // =====================================================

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
        const PickRay& ray,
        const AABB* localBounds,
        std::array<float, 4> cut,
        const FaceTree* tree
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

        // =====================================================
        // BROAD-PHASE SPATIAL REJECTION
        // =====================================================

        // Test the already transformed local ray against
        // the original cached mesh bounding box.
        //
        // Reusing local bounds avoids rebuilding a spatial
        // acceleration structure after object translation,
        // rotation or non-uniform scaling.
        //
        // A positive bounding box intersection only indicates
        // that a visible triangle intersection is possible.
        if (
            localBounds &&
            !mayIntersectBounds(
                *localBounds,
                origin,
                direction,
                ray.maxDistance
            )
        )
        {
            return std::nullopt;
        }

        // =====================================================
        // NARROW-PHASE TRIANGLE INTERSECTION
        // =====================================================

        const auto& vertices = mesh.vertices();
        const auto& faces = mesh.faces();

        std::optional<PickHit> hit;

        double closest = ray.maxDistance;

        const auto overlaps = [&](const AABB& box)
        {
            return mayIntersectBounds(box, origin, direction, closest);
        };

        const bool twoSided = cut[0] || cut[1] || cut[2];
        const auto test = [&](std::size_t i)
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

            const double signedDet = checked(math::dot(ab, p));
            const double det = std::abs(signedDet);
            const bool front = signedDet > 0.0;

            const double threshold = checked(
                PARALLEL_TOLERANCE *
                directionLength *
                math::norm(ab) *
                math::norm(ac)
            );

            // Match the renderer without changing the vertex order.

            if (det <= threshold || (!front && !twoSided))
            {
                return false;
            }

            // =================================================
            // BARYCENTRIC COORDINATES
            // =================================================

            // Compare barycentric numerators before dividing.
            const auto offset = math::subtract(origin, a);

            const double sign = front ? 1.0 : -1.0;
            const double u = sign * checked(math::dot(offset, p));

            if (u < 0.0 || u > det)
            {
                return false;
            }

            const auto q = math::cross(offset, ab);

            const double v = sign * checked(math::dot(direction, q));

            if (v < 0.0 || v > det - u)
            {
                return false;
            }

            // =================================================
            // CLOSEST VISIBLE INTERSECTION
            // =================================================

            const double t = checked(
                math::dot(ac, q) / signedDet
            );

            // Tree traversal can reorder equal-depth hits.
            if (t >= 0.0 && (t < closest ||
                (hit && t == closest && i < hit->faceIndex)))
            {
                // Reject hidden hits before shortening the ray.
                const math::Vector3 n{cut[0], cut[1], cut[2]};
                const double side = checked(std::fma(
                    t, math::dot(n, direction),
                    math::dot(n, origin) + cut[3]
                ));

                if (side > 0.0)
                {
                    return false;
                }

                closest = t;

                // u and v are the numerators for B and C.
                // Match the edge test's subtraction order for A.
                hit = PickHit{
                    i,
                    t,
                    {((det - u) - v) / det, u / det, v / det},
                    front
                };
            }
            return false;
        };
        FaceTree::visit(mesh, tree, overlaps, test);

        return hit;
    }
}