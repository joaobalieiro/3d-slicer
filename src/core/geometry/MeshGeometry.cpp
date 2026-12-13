#include "MeshGeometry.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>

namespace slicer::geometry
{
    namespace
    {
        bool isFinite(const math::Vector3& v)
        {
            return std::isfinite(v.x) &&
                   std::isfinite(v.y) &&
                   std::isfinite(v.z);
        }
    }

    math::Vector3 faceNormalVector(
        const Mesh& mesh,
        std::size_t faceIndex
    )
    {
        const auto& face = mesh.faces().at(faceIndex);
        const auto& vertices = mesh.vertices();

        const auto& a = vertices[face.indices[0]];
        const auto& b = vertices[face.indices[1]];
        const auto& c = vertices[face.indices[2]];

        const math::Vector3 edge1 =
            math::subtract(b, a);

        const math::Vector3 edge2 =
            math::subtract(c, a);

        // Finite vertex coordinates do not guarantee
        // representable edge differences.
        if (!isFinite(edge1) || !isFinite(edge2))
        {
            throw std::overflow_error(
                "Face edge calculation produced a non-finite result."
            );
        }

        const math::Vector3 normal =
            math::cross(edge1, edge2);

        if (!isFinite(normal))
        {
            throw std::overflow_error(
                "Face cross product produced a non-finite result."
            );
        }

        return normal;
    }

    std::optional<math::Vector3> faceUnitNormal(
        const Mesh& mesh,
        std::size_t faceIndex
    )
    {
        const math::Vector3 normal =
            faceNormalVector(mesh, faceIndex);

        return math::normalize(normal);
    }

    double faceArea(
        const Mesh& mesh,
        std::size_t faceIndex
    )
    {
        const math::Vector3 normal =
            faceNormalVector(mesh, faceIndex);

        const double magnitude = math::norm(normal);

        if (std::isfinite(magnitude))
        {
            return 0.5 * magnitude;
        }

        // The full magnitude may overflow even when half
        // of that magnitude is still representable.
        return math::norm(math::scale(normal, 0.5));
    }

    double surfaceArea(const Mesh& mesh)
    {
        double total = 0.0;
        double compensation = 0.0;

        for (std::size_t i = 0; i < mesh.faceCount(); ++i)
        {
            const double area = faceArea(mesh, i);

            // Kahan compensated summation reduces the loss
            // of small contributions during accumulation.
            const double corrected = area - compensation;
            const double next = total + corrected;

            if (!std::isfinite(next))
            {
                throw std::overflow_error(
                    "Mesh surface area exceeds the numeric range."
                );
            }

            compensation = (next - total) - corrected;
            total = next;
        }

        return total;
    }

    math::Vector3 AABB::center() const noexcept
    {
        return {
            std::midpoint(minimum.x, maximum.x),
            std::midpoint(minimum.y, maximum.y),
            std::midpoint(minimum.z, maximum.z)
        };
    }

    math::Vector3 AABB::dimensions() const
    {
        const math::Vector3 result =
            math::subtract(maximum, minimum);

        if (!isFinite(result))
        {
            throw std::overflow_error(
                "Bounding box dimensions exceed the numeric range."
            );
        }

        return result;
    }

    std::optional<AABB> boundingBox(const Mesh& mesh)
    {
        const auto& vertices = mesh.vertices();

        if (vertices.empty())
        {
            return std::nullopt;
        }

        // Initialize from a real vertex rather than the origin.
        // The origin may lie outside the mesh.
        AABB box{
            vertices.front(),
            vertices.front()
        };

        for (const auto& vertex : vertices)
        {
            box.minimum.x =
                std::min(box.minimum.x, vertex.x);

            box.minimum.y =
                std::min(box.minimum.y, vertex.y);

            box.minimum.z =
                std::min(box.minimum.z, vertex.z);

            box.maximum.x =
                std::max(box.maximum.x, vertex.x);

            box.maximum.y =
                std::max(box.maximum.y, vertex.y);

            box.maximum.z =
                std::max(box.maximum.z, vertex.z);
        }

        return box;
    }

    namespace
    {
        // Validate the area tolerance even when the mesh is empty.
        void validateAreaTolerance(double tolerance)
        {
            if (!std::isfinite(tolerance) || tolerance < 0.0)
            {
                throw std::invalid_argument(
                    "Area tolerance must be finite and non-negative."
                );
            }
        }
    }

    bool isFaceDegenerate(
        const Mesh& mesh,
        std::size_t faceIndex,
        double areaToleranceMm2
    )
    {
        validateAreaTolerance(areaToleranceMm2);

        return faceArea(mesh, faceIndex) <= areaToleranceMm2;
    }

    std::size_t countDegenerateFaces(
        const Mesh& mesh,
        double areaToleranceMm2
    )
    {
        validateAreaTolerance(areaToleranceMm2);

        std::size_t count = 0;

        for (std::size_t i = 0; i < mesh.faceCount(); ++i)
        {
            if (faceArea(mesh, i) <= areaToleranceMm2)
            {
                ++count;
            }
        }

        return count;
    }
}