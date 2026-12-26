#include "ObjectState.hpp"

#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <utility>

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
            const Transform& transform,
            const std::vector<unsigned char>* referenced,
            geometry::AABB& surface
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

            // Keep the common fully indexed path free of membership checks.
            if (!referenced)
            {
                for (std::size_t i = 1; i < vertices.size(); ++i)
                {
                    box.include(map.direction(vertices[i]));
                }
                return box;
            }

            const auto seed = mesh.faces().front().indices.front();
            const auto point = map.direction(vertices[seed]);
            surface = {point, point};

            for (std::size_t i = 0; i < vertices.size(); ++i)
            {
                const auto value = map.direction(vertices[i]);
                box.include(value);
                if ((*referenced)[i])
                {
                    surface.include(value);
                }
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

        if (mesh.faceCount() == 0)
        {
            return;
        }

        std::vector<unsigned char> used(mesh.vertexCount(), 0);
        std::size_t count = 0;
        for (const auto& face : mesh.faces())
        {
            for (const auto index : face.indices)
            {
                if (!used[index])
                {
                    used[index] = 1;
                    ++count;
                }
            }
        }

        if (count < mesh.vertexCount())
        {
            const auto& vertices = mesh.vertices();
            const auto first = vertices[mesh.faces().front().indices.front()];
            m_surfaceLocal = {first, first};
            for (std::size_t i = 0; i < used.size(); ++i)
            {
                if (used[i])
                {
                    m_surfaceLocal.include(vertices[i]);
                }
            }

            m_surfaceLinear = m_surfaceLocal;
            m_surfaceWorld = m_surfaceLocal;
            m_referenced = std::make_shared<const std::vector<unsigned char>>(
                std::move(used)
            );
        }

        // Build once during CPU import. Optional acceleration must not
        // reject an otherwise usable mesh when storage is insufficient.
        try
        {
            m_tree = std::make_shared<const geometry::FaceTree>(mesh);
        }
        catch (const std::bad_alloc&)
        {
            m_tree.reset();
        }
        catch (const std::length_error&)
        {
            m_tree.reset();
        }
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
        auto surfaceLinear = m_surfaceLinear;
        const auto linear =
            sameLinearPart(model, m_transform.modelMatrix())
                ? m_linear
                : linearBounds(m_mesh, next, m_referenced.get(), surfaceLinear);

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

        if (m_referenced)
        {
            const geometry::AABB surfaceWorld{
                math::transformPoint(offset, surfaceLinear.minimum),
                math::transformPoint(offset, surfaceLinear.maximum)
            };
            (void)surfaceWorld.dimensions();
            m_surfaceWorld = surfaceWorld;
            m_surfaceLinear = surfaceLinear;
        }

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
        m_surfaceLinear = m_surfaceLocal;
        m_surfaceWorld = m_surfaceLocal;
    }
}