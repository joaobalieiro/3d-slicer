#include "MeshTopology.hpp"

#include <algorithm>
#include <functional>
#include <unordered_map>

namespace slicer::geometry
{
    namespace
    {
        struct EdgeKey
        {
            VertexIndex first;
            VertexIndex second;

            bool operator==(const EdgeKey&) const = default;
        };

        struct EdgeKeyHash
        {
            std::size_t operator()(const EdgeKey& key) const
            {
                const std::size_t h1 =
                    std::hash<VertexIndex>{}(key.first);

                const std::size_t h2 =
                    std::hash<VertexIndex>{}(key.second);

                // Combine both endpoint hashes using
                // unsigned arithmetic.
                return h1 ^ (
                    h2 +
                    static_cast<std::size_t>(0x9e3779b9U) +
                    (h1 << 6) +
                    (h1 >> 2)
                );
            }
        };

        using EdgeLookup = std::unordered_map<
            EdgeKey,
            std::size_t,
            EdgeKeyHash
        >;

        bool hasRepeatedIndices(const Triangle& face)
        {
            const auto& indices = face.indices;

            return indices[0] == indices[1] ||
                   indices[1] == indices[2] ||
                   indices[2] == indices[0];
        }

        void buildEdgeIncidences(
            const Mesh& mesh,
            TopologyReport& report
        )
        {
            EdgeLookup lookup;

            report.faceEdges.resize(mesh.faceCount());

            for (
                std::size_t faceIndex = 0;
                faceIndex < mesh.faceCount();
                ++faceIndex
            )
            {
                const auto& face = mesh.faces()[faceIndex];

                // Repeated indices would introduce self-loops
                // or multiple incidences of the same face.
                if (hasRepeatedIndices(face))
                {
                    ++report.skippedRepeatedIndexFaceCount;
                    continue;
                }

                FaceEdgeIndices edgeIndices{};

                for (
                    std::size_t localEdge = 0;
                    localEdge < 3;
                    ++localEdge
                )
                {
                    const VertexIndex from =
                        face.indices[localEdge];

                    const VertexIndex to =
                        face.indices[(localEdge + 1) % 3];

                    const EdgeKey key{
                        std::min(from, to),
                        std::max(from, to)
                    };

                    const auto [iterator, inserted] =
                        lookup.try_emplace(
                            key,
                            report.edges.size()
                        );

                    if (inserted)
                    {
                        report.edges.push_back(
                            EdgeInfo{
                                key.first,
                                key.second,
                                {}
                            }
                        );
                    }

                    const std::size_t edgeIndex =
                        iterator->second;

                    report.edges[edgeIndex]
                        .incidences.push_back(
                            EdgeIncidence{
                                faceIndex,
                                from == key.first
                            }
                        );

                    edgeIndices[localEdge] = edgeIndex;
                }

                report.faceEdges[faceIndex] = edgeIndices;

                ++report.analyzedFaceCount;
            }
        }

        void classifyEdges(TopologyReport& report)
        {
            for (const auto& edge : report.edges)
            {
                const std::size_t incidenceCount =
                    edge.incidences.size();

                if (incidenceCount == 1)
                {
                    ++report.boundaryEdgeCount;
                }
                else if (incidenceCount == 2)
                {
                    ++report.twoFaceEdgeCount;

                    const bool firstForward =
                        edge.incidences[0].forward;

                    const bool secondForward =
                        edge.incidences[1].forward;

                    // A consistently oriented pair of faces
                    // traverses its common edge in opposite directions.
                    if (firstForward == secondForward)
                    {
                        ++report.inconsistentWindingEdgeCount;
                    }
                }
                else if (incidenceCount > 2)
                {
                    ++report.nonManifoldEdgeCount;
                }
            }
        }

        void findConnectedComponents(
            TopologyReport& report
        )
        {
            report.faceComponents.resize(
                report.faceEdges.size()
            );

            std::vector<bool> visitedEdges(
                report.edges.size(),
                false
            );

            // The vector acts as a BFS queue.
            // A moving head avoids shifting existing elements.
            std::vector<std::size_t> queue;

            for (
                std::size_t startFace = 0;
                startFace < report.faceEdges.size();
                ++startFace
            )
            {
                if (!report.faceEdges[startFace] ||
                    report.faceComponents[startFace])
                {
                    continue;
                }

                const std::size_t componentIndex =
                    report.componentCount++;

                queue.clear();

                report.faceComponents[startFace] =
                    componentIndex;

                queue.push_back(startFace);

                for (
                    std::size_t head = 0;
                    head < queue.size();
                    ++head
                )
                {
                    const std::size_t currentFace =
                        queue[head];

                    const auto& edgeIndices =
                        *report.faceEdges[currentFace];

                    for (const auto edgeIndex : edgeIndices)
                    {
                        // Process each edge only once, even when
                        // many faces share the same edge.
                        if (visitedEdges[edgeIndex])
                        {
                            continue;
                        }

                        visitedEdges[edgeIndex] = true;

                        const auto& edge =
                            report.edges[edgeIndex];

                        for (const auto& incidence : edge.incidences)
                        {
                            const std::size_t neighbor =
                                incidence.faceIndex;

                            if (report.faceComponents[neighbor])
                            {
                                continue;
                            }

                            // Mark the face when enqueued to
                            // prevent duplicate queue entries.
                            report.faceComponents[neighbor] =
                                componentIndex;

                            queue.push_back(neighbor);
                        }
                    }
                }
            }
        }
    }

    TopologyReport analyzeTopology(const Mesh& mesh)
    {
        TopologyReport report;

        buildEdgeIncidences(mesh, report);
        classifyEdges(report);
        findConnectedComponents(report);

        return report;
    }

    std::vector<std::size_t> adjacentFaces(
        const TopologyReport& report,
        std::size_t faceIndex
    )
    {
        const auto& edgeIndices =
            report.faceEdges.at(faceIndex);

        std::vector<std::size_t> neighbors;

        if (!edgeIndices)
        {
            return neighbors;
        }

        for (const auto edgeIndex : *edgeIndices)
        {
            const auto& edge =
                report.edges.at(edgeIndex);

            for (const auto& incidence : edge.incidences)
            {
                if (incidence.faceIndex != faceIndex)
                {
                    neighbors.push_back(
                        incidence.faceIndex
                    );
                }
            }
        }

        // Faces may share more than one edge.
        // Return each neighboring face only once.
        std::sort(neighbors.begin(), neighbors.end());

        neighbors.erase(
            std::unique(
                neighbors.begin(),
                neighbors.end()
            ),
            neighbors.end()
        );

        return neighbors;
    }
}