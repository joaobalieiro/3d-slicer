#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <memory>
#include <optional>

#include "ObjectState.hpp"
#include "geometry/Picking.hpp"

namespace slicer::scene
{
    /**
     * @brief Contact on one original triangle of an immutable object.
     *
     * Retains only a session token, face index and barycentric weights.
     * Resolution takes O(1) time and space. No mesh lifetime is extended.
     */
    class SupportAnchor final
    {
    public:
        /**
         * @brief Binds the closest visible hit to the object that produced it.
         * @param object Active object with its current validated pose.
         * @param ray World ray in mm with a unit direction.
         * @param cut Optional local clipping plane as in pickFace().
         * @return A contact only if the closest visible hit is front-facing.
         * @throws std::invalid_argument For invalid picking inputs.
         * @throws std::overflow_error For non-finite geometric calculations.
         *
         * Time: O(1) on bounds rejection, otherwise O(F), O(1) space.
         */
        [[nodiscard]] static std::optional<SupportAnchor> pick(
            const ObjectState& object,
            const geometry::PickRay& ray,
            std::array<float, 4> cut = {})
        {
            const auto hit = geometry::pickFace(
                object.mesh(),
                object.transform().inverseMatrix(),
                ray,
                &object.localBounds(),
                cut,
                object.faceTree()
            );

            if (!hit || !hit->frontFacing)
            {
                return std::nullopt;
            }

            return SupportAnchor(object, *hit);
        }

        /**
         * @brief Transforms the oriented unit normal by the inverse transpose.
         * @param object Current owner or pose preview.
         * @return A unit world vector, or no value for a stale or flat face.
         * @throws std::overflow_error On unrepresentable calculations.
         * Time and extra space are O(1).
         */
        [[nodiscard]] std::optional<math::Vector3> worldNormal(
            const ObjectState& object) const
        {
            if (!m_owner || m_owner != object.identity()) return std::nullopt;
            const auto n = geometry::faceUnitNormal(object.mesh(), m_face);
            if (!n) return std::nullopt;
            const auto w = math::transform(
                math::transpose(object.transform().inverseMatrix()),
                {n->x, n->y, n->z, 0}
            );
            return math::normalize({w.x, w.y, w.z});
        }

        /** @return Original triangle index in the owning mesh. */
        [[nodiscard]] std::size_t faceIndex() const noexcept
        {
            return m_face;
        }

        /** @return Dimensionless weights in the triangle's index order. */
        [[nodiscard]] std::array<double, 3> weights() const noexcept
        {
            return m_weights;
        }

        /**
         * @brief Evaluates the contact using the current pose and pivot.
         * @param object Candidate owner of the contact.
         * @return World position in mm or std::nullopt for a stale binding.
         * @throws std::overflow_error If the result is not representable.
         */
        [[nodiscard]] std::optional<math::Vector3> worldPoint(
            const ObjectState& object) const
        {
            if (!m_owner || m_owner != object.identity())
            {
                return std::nullopt;
            }

            const auto& mesh = object.mesh();
            const auto& indices = mesh.faces()[m_face].indices;
            const auto& a = mesh.vertices()[indices[0]];
            const auto& b = mesh.vertices()[indices[1]];
            const auto& c = mesh.vertices()[indices[2]];

            // Two convex interpolations keep each coordinate bounded.
            // At C the other two weights sum to zero.
            const double ab = m_weights[0] + m_weights[1];

            const auto coordinate = [&](double x, double y, double z)
            {
                if (ab == 0.0)
                {
                    return z;
                }

                const double xy = std::lerp(x, y, m_weights[1] / ab);

                return std::lerp(
                    xy,
                    z,
                    m_weights[2] / (ab + m_weights[2])
                );
            };

            return AffineMap(object.transform()).point({
                coordinate(a.x, b.x, c.x),
                coordinate(a.y, b.y, c.y),
                coordinate(a.z, b.z, c.z)
            });
        }

    private:
        SupportAnchor(
            const ObjectState& object,
            const geometry::PickHit& hit
        )
            : m_owner(object.identity()),
              m_face(hit.faceIndex),
              m_weights(hit.weights)
        {
        }

        std::shared_ptr<const ObjectState::Identity> m_owner;

        std::size_t m_face;

        std::array<double, 3> m_weights;
    };
}