#pragma once

#include "PlanarArrangement.hpp"
#include "Regions.hpp"

#include <optional>

namespace slicer::slicing
{
    /// Bit i selects state i. States are outside, A only, B only, both.
    enum class BooleanOp : unsigned
    {
        Union               = 0b1110,
        GroupA              = 0b1010,
        GroupB              = 0b1100,
        Intersection        = 0b1000,
        DifferenceAB        = 0b0010,
        DifferenceBA        = 0b0100,
        SymmetricDifference = 0b0110
    };

    struct BooleanOverlay
    {
        PlanarArrangement graph;
        std::vector<unsigned char> left; ///< State on the left of each half-edge.
        std::vector<bool> original;      ///< Vertices from original input endpoints.
        std::size_t firstB = 0;          ///< Source indices list A before B.
        std::optional<double> z;         ///< Plane in mm, absent for two empty spans.
    };

    struct BooleanLoop
    {
        std::vector<std::size_t> path;    ///< Half-edges with material on the left.
        std::optional<double> signedArea; ///< In mm^2. Negative for holes.
    };

    struct BooleanResult
    {
        std::vector<BooleanLoop> loops;
        std::optional<double> area; ///< Zero for empty, absent if unresolved.
    };

    /**
     * @brief Label one arrangement for two groups of independently
     * classified solids. Each group represents their union.
     * @pre Inputs are unmodified classifyRegions() results.
     * @throws std::invalid_argument for invalid regions or different planes.
     * @throws std::logic_error for inconsistent winding propagation.
     *
     * Beyond building the arrangement, for N source segments, C connected
     * components, H half-edges, U uses and J ray candidates, time is
     * O(H + U + (N+C) log(C+1) + J). Additional space is O(N+H).
     */
    [[nodiscard]] BooleanOverlay buildBooleanOverlay(
        std::span<const RegionSet> a,
        std::span<const RegionSet> b
    );

    /**
     * @brief Extract regularized material boundaries in O(H) time and space.
     * @pre Input is an unmodified buildBooleanOverlay() result.
     * Paths index its graph. Point and line contacts have no material area.
     * Unresolved boundaries remain inspectable without publishing a net area.
     * The area filter targets half the binary64 digits for XY rounding.
     */
    [[nodiscard]] BooleanResult selectBoolean(
        const BooleanOverlay& overlay,
        BooleanOp op
    );
}