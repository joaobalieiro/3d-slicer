#include "ObjectState.hpp"

#include <cmath>
#include <cstddef>
#include <stdexcept>

namespace slicer::scene
{
    namespace
    {
        // =====================================================
        // INPUT VALIDATION
        // =====================================================

        bool validInterval(double low, double high)
        {
            return std::isfinite(low) &&
                   std::isfinite(high) &&
                   low <= high;
        }

        // =====================================================
        // LINEAR TRANSFORMATION COMPARISON
        // =====================================================

        bool sameLinearPart(
            const math::Matrix4& a,
            const math::Matrix4& b
        )
        {
            // Exact comparison prevents small rotations from being
            // mistaken for pure translations on large meshes.
            for (std::size_t row = 0; row < 3; ++row)
            {
                for (std::size_t column = 0; column < 3; ++column)
                {
                    if (a(row, column) != b(row, column))
                    {
                        return false;
                    }
                }
            }

            return true;
        }

        // =====================================================
        // TRANSFORMED VERTEX BOUNDS
        // =====================================================

        geometry::AABB linearBounds(
            const geometry::Mesh& mesh,
            const Transform& transform
        )
        {
            // Capture the validated transformation once
            // for the complete vertex traversal.
            const AffineMap map(transform);

            // For M(p) = A*p + b, cache the extrema of A*p only.
            // The affine offset b includes the pivot correction.
            //
            // Excluding b allows subsequent pure translations
            // to reuse these bounds without visiting the mesh.
            const auto& vertices = mesh.vertices();

            // Initialize the bounding box from a real
            // transformed vertex, preserving tight bounds.
            const auto first = map.direction(
                vertices.front()
            );

            geometry::AABB box{
                first,
                first
            };

            // Visit every stored vertex, including vertices
            // that are not referenced by triangular faces.
            for (std::size_t i = 1; i < vertices.size(); ++i)
            {
                box.include(
                    map.direction(vertices[i])
                );
            }

            return box;
        }
    }

    // =========================================================
    // OBJECT INITIALIZATION
    // =========================================================

    ObjectState::ObjectState(
        const geometry::Mesh& mesh,
        const geometry::AABB& localBounds
    )
        : m_mesh(mesh),
          m_local(localBounds),
          m_linear(localBounds),
          m_world(localBounds)
    {
        const auto& low = m_local.minimum;
        const auto& high = m_local.maximum;

        if (mesh.vertexCount() == 0 ||
            !validInterval(low.x, high.x) ||
            !validInterval(low.y, high.y) ||
            !validInterval(low.z, high.z))
        {
            throw std::invalid_argument(
                "Invalid mesh or local bounds."
            );
        }

        // Finite endpoints can still produce an infinite extent.
        (void)m_local.dimensions();

        // Preserve the original imported coordinates while
        // establishing the local rotation and scaling pivot.
        m_transform = Transform(m_local.center());
    }

    // =========================================================
    // TRANSACTIONAL POSE UPDATE
    // =========================================================

    void ObjectState::setPose(const Transform::Pose& pose)
    {
        // Prepare an independent candidate without modifying
        // the committed transformation or bounding boxes.
        Transform next = m_transform;

        next.setPose(pose);

        const auto& model = next.modelMatrix();

        // Reuse the cached linear bounds whenever the rotation
        // and scale remain unchanged.
        const auto linear =
            sameLinearPart(model, m_transform.modelMatrix())
                ? m_linear
                : linearBounds(m_mesh, next);

        // Apply the absolute offset to both extrema.
        // Updating the previous world box incrementally
        // would accumulate floating-point drift.
        const auto offset = math::translation({
            model(0, 3),
            model(1, 3),
            model(2, 3)
        });

        const geometry::AABB world{
            math::transformPoint(offset, linear.minimum),
            math::transformPoint(offset, linear.maximum)
        };

        // Validate the final dimensions before committing.
        (void)world.dimensions();

        // All remaining assignments are non-throwing value copies.
        m_transform = next;
        m_linear = linear;
        m_world = world;
    }

    // =========================================================
    // ORIGINAL POSE RESTORATION
    // =========================================================

    void ObjectState::reset()
    {
        m_transform.reset();

        m_linear = m_local;
        m_world = m_local;
    }
}