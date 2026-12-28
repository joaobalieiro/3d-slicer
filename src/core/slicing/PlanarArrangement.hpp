#pragma once

#include "SegmentRelation.hpp"

namespace slicer::slicing
{
    struct EdgeUse
    {
        std::size_t source; ///< Index of the original segment.
        bool reversed;      ///< True when the source opposes the stored direction.
    };

    struct PlanarEdge
    {
        std::size_t from, to;           ///< Vertex indices.
        std::size_t firstUse, useCount; ///< Contiguous range in uses.
    };

    struct PlanarArrangement
    {
        std::vector<Point2> vertices; ///< Rounded XY in mm. IDs define identity.
        std::vector<PlanarEdge> edges;
        std::vector<EdgeUse> uses;

        /// Exact vertex ID of each input segment's start.
        std::vector<std::size_t> starts;

        /// Half-edge 2*i follows edge i. Its twin is (2*i + 1).
        /// next[h] continues around the face on the left of h.
        std::vector<std::size_t> next;

        /// Edges with distinct vertices but identical rounded XY.
        std::vector<std::size_t> collapsed;

        [[nodiscard]] std::size_t origin(std::size_t h) const
        {
            const auto& e = edges.at(h / 2);
            return (h & 1) ? e.to : e.from;
        }
    };

    struct FaceLink
    {
        std::size_t halfEdge;
        std::size_t source;
    };

    /**
     * @brief Group faces occupied by A across shared edges,
     *        never just vertices.
     *
     * @pre Use a valid arrangement. State bit 0 denotes A.
     *      Each link joins a local exterior to the material
     *      side of an enclosing source in [0, firstB).
     *
     * @return Smallest A source per left half-edge,
     *         or firstB outside A.
     *
     * @throws std::logic_error for inconsistent labels or links.
     *
     * Near-linear in half-edges, uses and links,
     * with linear storage.
     */
    [[nodiscard]] std::vector<std::size_t> materialSources(
        const PlanarArrangement& graph,
        std::span<const unsigned char> left,
        std::size_t firstB,
        std::span<const FaceLink> links
    );

    /**
     * @brief Split directed segments in a single XY plane, in mm.
     *
     * Shares coincident fragments without losing source directions.
     * Boundary walks may be open-chain round trips or hole boundaries.
     * They do not yet classify material. Input storage is not retained.
     * Same floating-point requirements as classifySegments().
     *
     * @throws std::invalid_argument for non-finite or zero-length segments.
     * Allocation errors propagate.
     *
     * For N segments, P overlapping projections on the chosen axis and
     * B overlapping boxes, O(P + (N+B) log(N+B+1)) time, O(N+B) space.
     */
    [[nodiscard]] PlanarArrangement buildArrangement(
        std::span<const Segment2> segments
    );
}