#pragma once

#include "PlanarArrangement.hpp"
#include "Regions.hpp"

#include <array>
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
        std::optional<double> z;         ///< Absent for XY projections or no inputs.

        /// For projections with A present, the representative
        /// A source on the left of each half-edge.
        /// firstB denotes the exterior.
        std::vector<std::size_t> material;

        /// Projection only. B sources are local to the lower layer.
        /// With B present, graph.starts.size() - firstB denotes its exterior.
        std::vector<std::size_t> lowerMaterial;
    };

    struct BooleanLoop
    {
        std::vector<std::size_t> path;    ///< Half-edges with material on the left.
        std::optional<double> signedArea; ///< In mm^2. Negative for holes.
    };

    /// Free space to the left of each boundary, in the input graph.
    struct VoidSection
    {
        struct Pocket
        {
            double area; ///< Net free area in mm^2.
            std::vector<BooleanLoop> boundaries; ///< Outer loop first.
            std::array<std::size_t, 2> corner{}; ///< Ordered local source IDs.
        };

        std::vector<Pocket> pockets;
        std::vector<BooleanLoop> exterior; ///< Boundaries of unbounded space.
    };

    /**
     * @brief Classify the complement of the union in one XY section.
     * @pre Use an unmodified buildBooleanOverlay() result.
     * @throws std::invalid_argument for a nonempty XY projection.
     * @return Empty optional for unresolved boundaries or net areas.
     * A bounded pocket may still open through another layer.
     * For H half-edges, U edge uses, C exterior walks and J ray
     * candidates, O(H log(C+2) + U + J) time and O(H + U) space.
     */
    [[nodiscard]] std::optional<VoidSection> classifyVoids(
        const BooleanOverlay& overlay
    );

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

    /// Borrowed sections of one plane, in source order.
    struct PlaneRegions
    {
        std::span<const RegionSet> parts;
        std::span<const RegionSet> supports{};
    };

    /**
     * @brief Project two planes onto XY without changing their original Z.
     *
     * @pre Both blocks in each group contain unmodified classified sections.
     * @throws std::invalid_argument for invalid regions or mixed Z within a group.
     *
     * Same cost and winding requirements as buildBooleanOverlay().
     * Sources list A before B and parts before supports inside each group.
     * Set trackMaterial to false to skip both material component maps.
     */
    [[nodiscard]] BooleanOverlay projectRegionsXY(
        PlaneRegions a,
        PlaneRegions b,
        bool trackMaterial = true
    );

    /**
     * @brief Identify pockets on shared free faces of a projection.
     * @pre Use the same sections, in the same order, as in projectRegionsXY().
     *      The lower plane is B, the upper plane is A.
     * @return For left[h] == 0, index into pockets or pockets.size() outside.
     * Missing result means the association could not be resolved.
     * O(H log(P+2) + U) plus containment queries, O(H+U) space,
     * for H half-edges, P pockets and U edge uses.
     */
    [[nodiscard]] std::optional<std::vector<std::size_t>> projectedVoids(
        const BooleanOverlay& map, const VoidSection& plane, bool lower
    );

    /**
     * @brief Extract regularized material boundaries in O(H) time and space.
     * @pre Input is an unmodified buildBooleanOverlay() or projectRegionsXY() result.
     * Paths index its graph. Point and line contacts have no material area.
     * Unresolved boundaries remain inspectable without publishing a net area.
     * The area filter targets half the binary64 digits for XY rounding.
     */
    [[nodiscard]] BooleanResult selectBoolean(
        const BooleanOverlay& overlay,
        BooleanOp op
    );
}