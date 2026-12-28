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

    void AABB::include(const math::Vector3& point) noexcept
    {
        minimum.x = std::min(minimum.x, point.x);
        minimum.y = std::min(minimum.y, point.y);
        minimum.z = std::min(minimum.z, point.z);

        maximum.x = std::max(maximum.x, point.x);
        maximum.y = std::max(maximum.y, point.y);
        maximum.z = std::max(maximum.z, point.z);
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
            box.include(vertex);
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

    FaceTree::FaceTree(const Mesh& mesh)
        : m_owner(&mesh), m_order(mesh.faceCount())
    {
        if (m_order.empty()) return;
        std::iota(m_order.begin(), m_order.end(), std::size_t{0});
        const auto& vertices = mesh.vertices();
        const auto& faces = mesh.faces();

        // The leaf size trades node storage for exact triangle tests.
        // Every face occurs once, including zero-area triangles.
        constexpr std::size_t leafSize = 12;
        const auto split = [&](auto&& recurse, std::size_t first,
                               std::size_t end) -> void
        {
            const auto p = vertices[faces[m_order[first]].indices[0]];
            AABB box{p, p};
            for (auto i = first; i < end; ++i)
            {
                for (auto v : faces[m_order[i]].indices)
                {
                    box.include(vertices[v]);
                }
            }
            const auto index = m_nodes.size();
            m_nodes.push_back({box});
            if (end - first <= leafSize)
            {
                m_nodes[index].first = first;
                m_nodes[index].end = end;
            }
            else
            {
                const auto d = math::subtract(box.maximum, box.minimum);
                const auto coord = d.x >= d.y && d.x >= d.z
                    ? &math::Vector3::x
                    : d.y >= d.z ? &math::Vector3::y : &math::Vector3::z;
                const auto key = [&](std::size_t id)
                {
                    const auto& f = faces[id].indices;
                    const double x = vertices[f[0]].*coord;
                    const double y = vertices[f[1]].*coord;
                    const double z = vertices[f[2]].*coord;
                    return std::midpoint((std::min)({x, y, z}),
                                         (std::max)({x, y, z}));
                };
                // Split in place by the longest axis. Each child still
                // bounds every vertex, including faces spanning the plane.
                const auto count = end - first;
                const double pivot = std::midpoint(
                    box.minimum.*coord, box.maximum.*coord
                );
                auto begin = m_order.begin();
                const auto cut = std::partition(
                    begin + first, begin + end,
                    [&](std::size_t id) { return key(id) < pivot; }
                );
                auto mid = static_cast<std::size_t>(cut - begin);

                // Keep the depth logarithmic for clusters and ties.
                const auto minimum = count / 4;
                if (mid - first < minimum || end - mid < minimum)
                {
                    mid = first + count / 2;
                    std::nth_element(begin + first, begin + mid, begin + end,
                        [&](auto a, auto b)
                        {
                            const double x = key(a), y = key(b);
                            return x == y ? a < b : x < y;
                        });
                }
                recurse(recurse, first, mid);
                recurse(recurse, mid, end);
            }
            // Child allocation may have invalidated node references.
            m_nodes[index].skip = m_nodes.size();
        };
        split(split, 0, m_order.size());
    }
}