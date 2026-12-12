#include "RenderMesh.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

#include "geometry/MeshGeometry.hpp"

namespace slicer::render
{
    namespace
    {
        float toFloat(double value)
        {
            constexpr double limit =
                static_cast<double>(
                    std::numeric_limits<float>::max()
                );

            if (!std::isfinite(value) ||
                value > limit ||
                value < -limit)
            {
                throw std::overflow_error(
                    "Vertex attribute exceeds the float range."
                );
            }

            return static_cast<float>(value);
        }

        void appendVector(
            std::vector<float>& attributes,
            const math::Vector3& vector
        )
        {
            attributes.push_back(toFloat(vector.x));
            attributes.push_back(toFloat(vector.y));
            attributes.push_back(toFloat(vector.z));
        }
    }

    std::size_t RenderMesh::vertexCount() const noexcept
    {
        return attributes.size() / componentsPerVertex;
    }

    RenderMesh buildRenderMesh(
        const geometry::Mesh& mesh
    )
    {
        RenderMesh result;

        constexpr std::size_t componentsPerFace =
            3 * RenderMesh::componentsPerVertex;

        // Check the multiplication before reserving storage.
        if (mesh.faceCount() >
            result.attributes.max_size() / componentsPerFace)
        {
            throw std::length_error(
                "Render mesh exceeds the attribute capacity."
            );
        }

        result.attributes.reserve(
            mesh.faceCount() * componentsPerFace
        );

        for (
            std::size_t i = 0;
            i < mesh.faceCount();
            ++i
        )
        {
            const auto normal =
                geometry::faceUnitNormal(mesh, i);

            // Faces without a defined normal cannot
            // contribute a valid flat-shaded triangle.
            if (!normal)
            {
                ++result.skippedFaceCount;
                continue;
            }

            const auto& face = mesh.faces()[i];

            for (const auto vertexIndex : face.indices)
            {
                const auto& position =
                    mesh.vertices()[vertexIndex];

                appendVector(
                    result.attributes,
                    position
                );

                appendVector(
                    result.attributes,
                    *normal
                );
            }
        }

        return result;
    }
}