#pragma once

#include <array>
#include <cstddef>
#include <optional>
#include <vector>

#include "Mesh.hpp"

namespace slicer::geometry
{
    /**
     * @brief Represents a face incidence on an edge.
     */
    struct EdgeIncidence
    {
        std::size_t faceIndex = 0;

        // True when the face traverses the edge
        // from its smaller to its larger vertex index.
        bool forward = false;
    };

    /**
     * @brief Represents a unique undirected mesh edge.
     *
     * The endpoints are stored in canonical order:
     * first < second.
     *
     * Each incidence preserves the original face orientation.
     */
    struct EdgeInfo
    {
        VertexIndex first = 0;
        VertexIndex second = 0;

        std::vector<EdgeIncidence> incidences;
    };

    /**
     * @brief Stores the three edge indices of an analyzed face.
     *
     * Each index references TopologyReport::edges.
     */
    using FaceEdgeIndices = std::array<std::size_t, 3>;

    /**
     * @brief Contains the results of a mesh topology analysis.
     *
     * Connectivity is based exclusively on shared vertex indices.
     *
     * Face components are connected through shared edges,
     * including edges with more than two incident faces.
     *
     * Faces with repeated vertex indices are excluded.
     * Geometric degeneracy is not evaluated.
     *
     * Component and edge indices are zero-based.
     *
     * The report describes the mesh at the time of analysis.
     * It must be rebuilt after changes to mesh connectivity.
     */
    struct TopologyReport
    {
        std::vector<EdgeInfo> edges;

        // Entries correspond to original mesh face indices.
        // Excluded faces contain std::nullopt.
        std::vector<std::optional<FaceEdgeIndices>> faceEdges;
        std::vector<std::optional<std::size_t>> faceComponents;

        std::size_t analyzedFaceCount = 0;
        std::size_t skippedRepeatedIndexFaceCount = 0;

        std::size_t boundaryEdgeCount = 0;
        std::size_t twoFaceEdgeCount = 0;
        std::size_t nonManifoldEdgeCount = 0;

        // Counts only edges with exactly two incident faces.
        std::size_t inconsistentWindingEdgeCount = 0;

        std::size_t componentCount = 0;
    };

    /**
     * @brief Analyzes the indexed topology of a triangular mesh.
     *
     * @param mesh Input mesh.
     * @return Edge incidences, face connectivity and diagnostic counts.
     *
     * The original mesh is not modified.
     *
     * Faces with repeated indices are excluded from the analysis.
     * Distinct indices with identical positions remain distinct.
     *
     * Average time complexity: O(F).
     * Worst-case time complexity: O(F^2).
     * Space complexity: O(F + E).
     */
    TopologyReport analyzeTopology(const Mesh& mesh);

    /**
     * @brief Returns the faces sharing an edge with a given face.
     *
     * @param report Valid report produced by analyzeTopology().
     * @param faceIndex Original mesh face index.
     * @return Sorted, unique neighboring face indices.
     *
     * The requested face is not included in the result.
     * Excluded faces have no neighbors.
     *
     * @throws std::out_of_range if the face index is invalid.
     *
     * Time complexity: O(K log K), where K is the number
     * of incidence records examined.
     */
    std::vector<std::size_t> adjacentFaces(
        const TopologyReport& report,
        std::size_t faceIndex
    );
}