#include "MeshLoader.hpp"

#include "StlReader.hpp"
#include "ObjReader.hpp"

#include <stdexcept>
#include <utility>

namespace slicer::io
{
    namespace
    {
        std::filesystem::path normalizedExtension(
            const std::filesystem::path& path
        )
        {
            // Preserve the native filesystem character
            // type, including wide characters on Windows.
            auto extension =
                path.extension().native();

            using Character =
                std::filesystem::path::value_type;

            // Supported extensions use ASCII letters.
            // Avoid locale-dependent case conversion.
            for (auto& character : extension)
            {
                if (
                    character >= static_cast<Character>('A') &&
                    character <= static_cast<Character>('Z')
                )
                {
                    character =
                        static_cast<Character>(
                            character + ('a' - 'A')
                        );
                }
            }

            return std::filesystem::path(extension);
        }

        // =====================================================
        // STL RESULT CONVERSION
        // =====================================================

        MeshLoadResult loadStl(
            const std::filesystem::path& path
        )
        {
            auto imported = readStl(path);

            const MeshFormat format =
                imported.format == StlFormat::Binary
                    ? MeshFormat::StlBinary
                    : MeshFormat::StlAscii;

            // STL stores triangles directly, so its
            // source and resulting face counts match.
            const std::size_t sourceFaceCount =
                imported.mesh.faceCount();

            // Transfer ownership of the mesh buffers
            // without copying the geometric data.
            return MeshLoadResult{
                std::move(imported.mesh),
                format,
                sourceFaceCount,
                0,
                imported.nonZeroAttributeCount
            };
        }

        // =====================================================
        // OBJ RESULT CONVERSION
        // =====================================================

        MeshLoadResult loadObj(
            const std::filesystem::path& path
        )
        {
            auto imported = readObj(path);

            return MeshLoadResult{
                std::move(imported.mesh),
                MeshFormat::Obj,
                imported.sourceFaceCount,
                imported.triangulatedPolygonCount,
                0
            };
        }
    }

    // =========================================================
    // PUBLIC MESH LOADING INTERFACE
    // =========================================================

    MeshLoadResult loadMesh(
        const std::filesystem::path& path
    )
    {
        const auto extension =
            normalizedExtension(path);

        if (extension == std::filesystem::path(".stl"))
        {
            return loadStl(path);
        }

        if (extension == std::filesystem::path(".obj"))
        {
            return loadObj(path);
        }

        throw std::runtime_error(
            "Unsupported mesh file extension. "
            "Supported extensions: .stl and .obj."
        );
    }
}