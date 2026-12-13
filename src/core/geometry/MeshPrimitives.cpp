#include "MeshPrimitives.hpp"

#include <cmath>
#include <stdexcept>

namespace slicer::geometry
{
    Mesh makeCube(double sideLengthMm)
    {
        if (!std::isfinite(sideLengthMm) ||
            sideLengthMm <= 0.0)
        {
            throw std::invalid_argument(
                "Cube side length must be finite and positive."
            );
        }

        const double h = sideLengthMm / 2.0;

        // Symmetric bounds must preserve the requested side length.
        // Extremely small values may underflow or round incorrectly.
        if (h == 0.0 || h + h != sideLengthMm)
        {
            throw std::underflow_error(
                "Cube half-side length is not representable."
            );
        }

        Mesh mesh;

        // =====================================================
        // BOTTOM VERTICES: Z = -h
        // =====================================================

        const auto v0 = mesh.addVertex({-h, -h, -h});
        const auto v1 = mesh.addVertex({ h, -h, -h});
        const auto v2 = mesh.addVertex({ h,  h, -h});
        const auto v3 = mesh.addVertex({-h,  h, -h});

        // =====================================================
        // TOP VERTICES: Z = +h
        // =====================================================

        const auto v4 = mesh.addVertex({-h, -h, h});
        const auto v5 = mesh.addVertex({ h, -h, h});
        const auto v6 = mesh.addVertex({ h,  h, h});
        const auto v7 = mesh.addVertex({-h,  h, h});

        // =====================================================
        // TRIANGULAR FACES
        // =====================================================

        // Bottom: outward normal along -Z.
        mesh.addFace(v0, v2, v1);
        mesh.addFace(v0, v3, v2);

        // Top: outward normal along +Z.
        mesh.addFace(v4, v5, v6);
        mesh.addFace(v4, v6, v7);

        // Front: outward normal along -Y.
        mesh.addFace(v0, v1, v5);
        mesh.addFace(v0, v5, v4);

        // Right: outward normal along +X.
        mesh.addFace(v1, v2, v6);
        mesh.addFace(v1, v6, v5);

        // Back: outward normal along +Y.
        mesh.addFace(v2, v3, v7);
        mesh.addFace(v2, v7, v6);

        // Left: outward normal along -X.
        mesh.addFace(v3, v0, v4);
        mesh.addFace(v3, v4, v7);

        return mesh;
    }
}