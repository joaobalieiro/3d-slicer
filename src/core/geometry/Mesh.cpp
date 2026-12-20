#include "Mesh.hpp"

#include <cmath>
#include <stdexcept>

namespace slicer::geometry
{
    void Mesh::reserveFaces(std::size_t count)
    {
        m_faces.reserve(count);
    }

    VertexIndex Mesh::addVertex(
        const math::Vector3& position
    )
    {
        if (!std::isfinite(position.x) ||
            !std::isfinite(position.y) ||
            !std::isfinite(position.z))
        {
            throw std::invalid_argument(
                "Vertex coordinates must be finite."
            );
        }

        const VertexIndex index = m_vertices.size();

        m_vertices.push_back(position);

        return index;
    }

    std::size_t Mesh::addFace(
        VertexIndex a,
        VertexIndex b,
        VertexIndex c
    )
    {
        const std::size_t count = m_vertices.size();

        if (a >= count || b >= count || c >= count)
        {
            throw std::out_of_range(
                "Face references a nonexistent vertex."
            );
        }

        const std::size_t index = m_faces.size();

        // Preserve the original winding and any degeneracy
        // for subsequent geometric and topological validation.
        m_faces.push_back(Triangle{{a, b, c}});

        return index;
    }

    const std::vector<math::Vector3>&
    Mesh::vertices() const noexcept
    {
        return m_vertices;
    }

    const std::vector<Triangle>&
    Mesh::faces() const noexcept
    {
        return m_faces;
    }

    std::size_t Mesh::vertexCount() const noexcept
    {
        return m_vertices.size();
    }

    std::size_t Mesh::faceCount() const noexcept
    {
        return m_faces.size();
    }
}