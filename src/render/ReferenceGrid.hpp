#pragma once

#include <cstddef>
#include <vector>

#include "geometry/MeshGeometry.hpp"

namespace slicer::render
{
    /**
     * @brief Stores expanded vertex attributes for spatial
     *        reference lines.
     *
     * Each vertex contains six interleaved float values:
     * position X, Y, Z followed by color R, G, B.
     *
     * Positions are expressed in world coordinates (mm).
     * Color components are dimensionless values in [0, 1].
     *
     * Each pair of consecutive vertices defines an
     * independent line segment.
     *
     * Reference lines are visual elements and do not
     * belong to the printable mesh geometry.
     */
    struct ReferenceGrid
    {
        static constexpr std::size_t componentsPerVertex = 6;

        std::vector<float> attributes;

        geometry::AABB bounds{};

        /**
         * @brief Returns the number of expanded vertex records.
         */
        std::size_t vertexCount() const noexcept;

        /**
         * @brief Returns the number of independent line segments.
         */
        std::size_t lineCount() const noexcept;
    };

    /**
     * @brief Generates the reference grid and Cartesian axes.
     *
     * The grid occupies a 100 x 100 mm region centered
     * at the world origin on the XY plane.
     *
     * Grid spacing is 10 mm, with major lines every 50 mm.
     *
     * The X and Y axes replace the corresponding central
     * grid lines. The positive Z axis extends to 50 mm.
     *
     * The returned bounding box includes all grid lines
     * and Cartesian axes.
     *
     * Independent of Qt and OpenGL.
     *
     * @return Reference line attributes and world-space bounds.
     *
     * Time complexity: O(N).
     * Space complexity: O(N).
     *
     * N is the number of generated line segments.
     */
    ReferenceGrid buildReferenceGrid();
}