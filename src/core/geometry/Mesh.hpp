#pragma once

#include <array>
#include <cstddef>
#include <vector>

#include "math/Vector.hpp"

namespace slicer::geometry
{
    /**
     * @brief Index identifying a vertex within a mesh.
     *
     * Uses the native container index type independently
     * of GPU-specific index formats.
     */
    using VertexIndex = std::size_t;

    /**
     * @brief Represents an indexed triangular face.
     *
     * The three indices reference vertices belonging
     * to the same mesh.
     *
     * Their order determines the orientation of the face.
     */
    struct Triangle
    {
        std::array<VertexIndex, 3> indices{};
    };

    /**
     * @brief Represents an indexed triangular surface mesh.
     *
     * Vertex positions use local Cartesian coordinates
     * measured in millimeters.
     *
     * Faces reference previously inserted vertices.
     *
     * Geometric degeneracy and topological validity
     * are evaluated separately from structural validity.
     *
     * This class is independent of Qt and OpenGL.
     */
    class Mesh
    {
    public:
        /**
         * @brief Reserves room for at least the specified total face count.
         *
         * The mesh size, winding, indices and vertex storage are preserved.
         * A growing allocation invalidates references to stored triangles.
         * A smaller request never shrinks the existing capacity.
         *
         * @param count Validated total number of triangles.
         * @throws std::length_error if count exceeds the storage limit.
         * @throws std::bad_alloc if allocation fails.
         */
        void reserveFaces(std::size_t count);

        /// Reserve vertex storage without changing vertex IDs or size.
        /// May invalidate references and throw on insufficient capacity.
        void reserveVertices(std::size_t count) { m_vertices.reserve(count); }

        /**
         * @brief Inserts a vertex into the mesh.
         *
         * @param position Vertex position in local coordinates (mm).
         * @return Index assigned to the inserted vertex.
         *
         * @throws std::invalid_argument if any coordinate is non-finite.
         *
         * Duplicate vertex positions are preserved.
         */
        VertexIndex addVertex(const math::Vector3& position);

        /**
         * @brief Inserts an indexed triangular face.
         *
         * @param a First vertex index.
         * @param b Second vertex index.
         * @param c Third vertex index.
         * @return Index assigned to the inserted face.
         *
         * @throws std::out_of_range if any vertex index
         *         does not exist in the mesh.
         *
         * The original index order is preserved.
         * Repeated indices and degenerate geometry are
         * not rejected by this method.
         */
        std::size_t addFace(
            VertexIndex a,
            VertexIndex b,
            VertexIndex c
        );

        /**
         * @brief Provides read-only access to vertex positions.
         *
         * @return Constant reference to the vertex container.
         *
         * References and iterators to individual elements
         * may be invalidated by subsequent vertex insertions.
         */
        const std::vector<math::Vector3>& vertices() const noexcept;

        /**
         * @brief Provides read-only access to triangular faces.
         *
         * @return Constant reference to the face container.
         *
         * References and iterators to individual elements
         * may be invalidated by subsequent face insertions.
         */
        const std::vector<Triangle>& faces() const noexcept;

        /**
         * @brief Returns the number of stored vertices.
         */
        std::size_t vertexCount() const noexcept;

        /**
         * @brief Returns the number of stored triangular faces.
         */
        std::size_t faceCount() const noexcept;

    private:
        std::vector<math::Vector3> m_vertices;
        std::vector<Triangle> m_faces;
    };
}