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

            const auto& face = mesh.faces()[i];

            std::array<math::Vector3, 3> converted{};

            // Quantize positions to the actual GPU precision.
            // Store the quantized values in double for subsequent
            // geometric calculations without float arithmetic.
            for (std::size_t corner = 0; corner < 3; ++corner)
            {
                const auto& position =
                    mesh.vertices()[face.indices[corner]];

                converted[corner] = {
                    static_cast<double>(toFloat(position.x)),
                    static_cast<double>(toFloat(position.y)),
                    static_cast<double>(toFloat(position.z))
                };
            }

            const auto convertedNormal = math::normalize(
                math::cross(
                    math::subtract(converted[1], converted[0]),
                    math::subtract(converted[2], converted[0])
                )
            );

            // Reject precision-induced degeneracy or orientation
            // reversal rather than silently losing source geometry.
            // This is distinct from an originally degenerate face,
            // which is intentionally skipped by the existing policy.
            if (
                !convertedNormal ||
                math::dot(*convertedNormal, *normal) <= 0.0
            )
            {
                throw std::range_error(
                    "Triangle geometry cannot be preserved "
                    "at GPU float precision."
                );
            }

            for (const auto& position : converted)
            {
                appendVector(
                    result.attributes,
                    position
                );

                appendVector(
                    result.attributes,
                    *convertedNormal
                );
            }
        }

        return result;
    }
}