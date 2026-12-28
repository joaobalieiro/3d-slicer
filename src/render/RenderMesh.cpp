#include "RenderMesh.hpp"

#include <algorithm>
#include <array>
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

        // The original normal was computed in double. If all three positions
        // round-trip through float exactly (typical binary STL), recomputing
        // the same normal has no effect. Other inputs retain the full guard.
        math::Vector3 checkedNormal(const geometry::Mesh& mesh, std::size_t i,
                                    const math::Vector3& original,
                                    std::array<math::Vector3, 3>& converted)
        {
            const auto& face = mesh.faces()[i].indices;
            bool exact = true;
            for (std::size_t j = 0; j < 3; ++j)
            {
                const auto& p = mesh.vertices()[face[j]];
                const math::Vector3 q{toFloat(p.x), toFloat(p.y), toFloat(p.z)};
                converted[j] = q;
                exact = exact && p.x == q.x && p.y == q.y && p.z == q.z;
            }
            if (exact) return original;

            const auto next = math::normalize(math::cross(
                math::subtract(converted[1], converted[0]),
                math::subtract(converted[2], converted[0])));
            if (!next || math::dot(*next, original) <= 0.0)
            {
                throw std::range_error(
                    "Triangle geometry cannot be preserved at GPU float precision."
                );
            }
            return *next;
        }
    }

    IndexedRenderMesh buildIndexedRenderMesh(const geometry::Mesh& mesh)
    {
        IndexedRenderMesh result;
        if (mesh.faceCount() == 0) return result;

        constexpr auto unused = (std::numeric_limits<std::uint32_t>::max)();
        std::vector<std::uint32_t> remap(mesh.vertexCount(), unused);
        const auto count = mesh.faceCount();
        // The source already owns three size_t indices per face.
        result.positions.reserve((std::min)(mesh.vertexCount(), count * 3));
        result.triangles.reserve(count);
        result.normals.reserve(count);
        for (std::size_t i = 0; i < count; ++i)
        {
            const auto normal = geometry::faceUnitNormal(mesh, i);
            if (!normal)
            {
                ++result.skippedFaceCount;
                continue;
            }

            std::array<math::Vector3, 3> converted{};
            const auto n = checkedNormal(mesh, i, *normal, converted);
            IndexedRenderMesh::Face indices{};
            for (std::size_t j = 0; j < 3; ++j)
            {
                auto& index = remap[mesh.faces()[i].indices[j]];
                if (index == unused)
                {
                    if (result.positions.size() >= unused)
                        throw std::length_error("Too many indexed display positions.");
                    index = static_cast<std::uint32_t>(result.positions.size());
                    const auto& p = converted[j];
                    result.positions.push_back({static_cast<float>(p.x),
                        static_cast<float>(p.y), static_cast<float>(p.z)});
                }
                indices[j] = index;
            }
            result.triangles.push_back(indices);
            result.normals.push_back({static_cast<float>(n.x), static_cast<float>(n.y),
                                      static_cast<float>(n.z)});
        }
        return result;
    }

    std::size_t RenderMesh::vertexCount() const noexcept
    {
        return attributes.size() / componentsPerVertex;
    }

    RenderMesh buildRenderMesh(
        const geometry::Mesh& mesh,
        std::size_t byteLimit,
        std::size_t vertexLimit
    )
    {
        RenderMesh result;

        constexpr std::size_t componentsPerFace =
            RenderMesh::componentsPerTriangle;

        constexpr std::size_t bytesPerFace =
            RenderMesh::bytesPerTriangle;

        // Derive capacity exclusively from container and
        // caller-specific API constraints.
        //
        // Division is performed before multiplication
        // to prevent integer overflow.
        const std::size_t maximumFaces = std::min({
            result.attributes.max_size() / componentsPerFace,
            byteLimit / bytesPerFace,
            vertexLimit / 3
        });

        std::size_t requiredFaces =
            mesh.faceCount();

        if (requiredFaces > maximumFaces)
        {
            // The source face count is only an upper bound.
            // Count renderable faces when necessary to avoid
            // rejecting meshes containing degenerate geometry.
            requiredFaces = 0;

            for (
                std::size_t i = 0;
                i < mesh.faceCount();
                ++i
            )
            {
                if (!geometry::faceUnitNormal(mesh, i))
                {
                    continue;
                }

                if (requiredFaces == maximumFaces)
                {
                    throw std::length_error(
                        "Render mesh exceeds the supported "
                        "graphics buffer capacity."
                    );
                }

                ++requiredFaces;
            }
        }

        // Let the allocator determine whether sufficient
        // memory is available for the requested geometry.
        result.attributes.reserve(
            requiredFaces * componentsPerFace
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

            std::array<math::Vector3, 3> converted{};
            const auto convertedNormal = checkedNormal(mesh, i, *normal, converted);

            for (const auto& position : converted)
            {
                appendVector(
                    result.attributes,
                    position
                );

                appendVector(
                    result.attributes,
                    convertedNormal
                );
            }
        }

        return result;
    }
}