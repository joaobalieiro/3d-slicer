#include "ImportedModel.hpp"

#include <stdexcept>
#include <utility>

namespace slicer::io
{
    ImportedModel loadImportedModel(
        const std::filesystem::path& path
    )
    {
        // Delegate file format selection and parsing
        // to the existing common mesh loading interface.
        auto imported = loadMesh(path);

        // A model must contain geometric data before
        // it can be considered for graphical integration.
        if (
            imported.mesh.vertexCount() == 0 ||
            imported.mesh.faceCount() == 0
        )
        {
            throw std::runtime_error(
                "Imported model contains no vertices or faces."
            );
        }

        // Compute the bounding box from the original
        // indexed mesh, including unreferenced vertices.
        const auto bounds =
            geometry::boundingBox(
                imported.mesh
            );

        if (!bounds)
        {
            throw std::runtime_error(
                "Imported model has no geometric bounds."
            );
        }

        // AABB::dimensions validates that all coordinate
        // extents are representable as finite doubles.
        const math::Vector3 dimensions =
            bounds->dimensions();

        // Transfer ownership of the imported mesh and
        // its metadata instead of copying mesh buffers.
        return ImportedModel{
            path,
            std::move(imported),
            *bounds,
            dimensions
        };
    }
}