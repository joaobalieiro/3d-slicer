#pragma once

#include "Mesh.hpp"

namespace slicer::geometry
{
    /**
     * @brief Creates an indexed triangular cube mesh.
     *
     * @param sideLengthMm Positive cube side length in mm.
     *
     * @return A cube centered at the local coordinate origin,
     *         containing eight vertices and twelve triangles.
     *
     * All faces follow outward-facing winding in a
     * right-handed Cartesian coordinate system.
     *
     * Vertices are shared between neighboring faces.
     *
     * @throws std::invalid_argument if the side length
     *         is non-finite or non-positive.
     *
     * @throws std::underflow_error if the half-side length
     *         cannot represent the requested dimensions
     *         exactly using symmetric double coordinates.
     *
     * Extreme valid dimensions may exceed the numeric
     * range of subsequent geometric calculations.
     *
     * Time complexity: O(1).
     * Space complexity: O(1).
     */
    Mesh makeCube(double sideLengthMm);
}