#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <string_view>

#include "render/ReferenceGrid.hpp"

using slicer::render::ReferenceGrid;
using slicer::render::buildReferenceGrid;

namespace
{
    using Triple = std::array<float, 3>;

    // =========================================================
    // EXPECTED REFERENCE CONFIGURATION
    // =========================================================

    constexpr float COLOR_EPSILON = 1e-7f;

    constexpr Triple MINOR_COLOR{
        80.0f / 255.0f,
        90.0f / 255.0f,
        102.0f / 255.0f
    };

    constexpr Triple MAJOR_COLOR{
        128.0f / 255.0f,
        139.0f / 255.0f,
        153.0f / 255.0f
    };

    constexpr Triple X_COLOR{
        239.0f / 255.0f,
        68.0f / 255.0f,
        68.0f / 255.0f
    };

    constexpr Triple Y_COLOR{
        34.0f / 255.0f,
        197.0f / 255.0f,
        94.0f / 255.0f
    };

    constexpr Triple Z_COLOR{
        59.0f / 255.0f,
        130.0f / 255.0f,
        246.0f / 255.0f
    };

    // =========================================================
    // TEST EXECUTION
    // =========================================================

    class TestRunner
    {
    public:
        template<typename Operation>
        void run(
            std::string_view name,
            Operation&& operation
        )
        {
            ++m_total;

            bool passed = false;

            try
            {
                passed = operation();
            }
            catch (const std::exception& error)
            {
                std::cerr
                    << "Unexpected exception: "
                    << error.what() << '\n';
            }
            catch (...)
            {
                std::cerr
                    << "Unexpected unknown exception.\n";
            }

            if (!passed)
            {
                ++m_failures;
            }

            auto& output =
                passed ? std::cout : std::cerr;

            output
                << (passed ? "[PASS] " : "[FAIL] ")
                << name << '\n';
        }

        int finish() const
        {
            std::cout
                << "\nTotal tests: "
                << m_total << '\n'
                << "Passed: "
                << m_total - m_failures << '\n'
                << "Failed: "
                << m_failures << '\n';

            return m_failures == 0
                ? EXIT_SUCCESS
                : EXIT_FAILURE;
        }

    private:
        std::size_t m_total = 0;
        std::size_t m_failures = 0;
    };

    // =========================================================
    // ATTRIBUTE ACCESS
    // =========================================================

    Triple positionAt(
        const ReferenceGrid& grid,
        std::size_t vertexIndex
    )
    {
        // Use checked access so malformed attribute
        // storage produces a controlled test failure.
        const std::size_t offset =
            vertexIndex * 6;

        return {
            grid.attributes.at(offset),
            grid.attributes.at(offset + 1),
            grid.attributes.at(offset + 2)
        };
    }

    Triple colorAt(
        const ReferenceGrid& grid,
        std::size_t vertexIndex
    )
    {
        const std::size_t offset =
            vertexIndex * 6 + 3;

        return {
            grid.attributes.at(offset),
            grid.attributes.at(offset + 1),
            grid.attributes.at(offset + 2)
        };
    }

    bool sameColor(
        const Triple& first,
        const Triple& second
    )
    {
        // Color components are normalized floats.
        // Their comparisons use a float-scale tolerance.
        for (std::size_t i = 0; i < 3; ++i)
        {
            if (
                !std::isfinite(first[i]) ||
                !std::isfinite(second[i]) ||
                std::abs(first[i] - second[i]) >
                    COLOR_EPSILON
            )
            {
                return false;
            }
        }

        return true;
    }

    // =========================================================
    // LINE SEGMENT COMPARISONS
    // =========================================================

    bool sameSegment(
        const Triple& a,
        const Triple& b,
        const Triple& c,
        const Triple& d
    )
    {
        // Independent line segments are undirected.
        // Reversed endpoint order describes the same line.
        return
            (a == c && b == d) ||
            (a == d && b == c);
    }

    bool containsLine(
        const ReferenceGrid& grid,
        const Triple& start,
        const Triple& end,
        const Triple& expectedColor
    )
    {
        for (
            std::size_t i = 0;
            i < grid.lineCount();
            ++i
        )
        {
            const std::size_t first = 2 * i;
            const std::size_t second = first + 1;

            if (
                sameSegment(
                    positionAt(grid, first),
                    positionAt(grid, second),
                    start,
                    end
                ) &&
                sameColor(
                    colorAt(grid, first),
                    expectedColor
                ) &&
                sameColor(
                    colorAt(grid, second),
                    expectedColor
                )
            )
            {
                return true;
            }
        }

        return false;
    }

    std::size_t countLinesWithColor(
        const ReferenceGrid& grid,
        const Triple& expectedColor
    )
    {
        std::size_t count = 0;

        for (
            std::size_t i = 0;
            i < grid.lineCount();
            ++i
        )
        {
            if (
                sameColor(
                    colorAt(grid, 2 * i),
                    expectedColor
                ) &&
                sameColor(
                    colorAt(grid, 2 * i + 1),
                    expectedColor
                )
            )
            {
                ++count;
            }
        }

        return count;
    }

    // =========================================================
    // BOUNDING BOX VALIDATION
    // =========================================================

    bool expectedBounds(
        const ReferenceGrid& grid
    )
    {
        const auto& a = grid.bounds.minimum;
        const auto& b = grid.bounds.maximum;

        return
            a.x == -50.0 &&
            a.y == -50.0 &&
            a.z == 0.0 &&
            b.x == 50.0 &&
            b.y == 50.0 &&
            b.z == 50.0;
    }

    bool containsAllVertices(
        const ReferenceGrid& grid
    )
    {
        const auto& a = grid.bounds.minimum;
        const auto& b = grid.bounds.maximum;

        for (
            std::size_t i = 0;
            i < grid.vertexCount();
            ++i
        )
        {
            const auto p = positionAt(grid, i);

            if (
                !std::isfinite(p[0]) ||
                !std::isfinite(p[1]) ||
                !std::isfinite(p[2]) ||
                p[0] < a.x || p[0] > b.x ||
                p[1] < a.y || p[1] > b.y ||
                p[2] < a.z || p[2] > b.z
            )
            {
                return false;
            }
        }

        return true;
    }

    bool tightBounds(
        const ReferenceGrid& grid
    )
    {
        if (grid.vertexCount() == 0)
        {
            return false;
        }

        Triple minimum = positionAt(grid, 0);
        Triple maximum = minimum;

        // Independently reconstruct the AABB from
        // the actual generated position attributes.
        for (
            std::size_t i = 1;
            i < grid.vertexCount();
            ++i
        )
        {
            const auto p = positionAt(grid, i);

            for (
                std::size_t axis = 0;
                axis < 3;
                ++axis
            )
            {
                minimum[axis] =
                    std::min(minimum[axis], p[axis]);

                maximum[axis] =
                    std::max(maximum[axis], p[axis]);
            }
        }

        const auto& a = grid.bounds.minimum;
        const auto& b = grid.bounds.maximum;

        return
            a.x == minimum[0] &&
            a.y == minimum[1] &&
            a.z == minimum[2] &&
            b.x == maximum[0] &&
            b.y == maximum[1] &&
            b.z == maximum[2];
    }
}

/**
 * @brief Validates CPU-side spatial reference generation.
 *
 * Tests attribute layout, Cartesian line geometry,
 * normalized colors, segment uniqueness and spatial bounds.
 *
 * Independent of Qt, OpenGL and GPU resources.
 */
int main()
{
    TestRunner tests;

    // =========================================================
    // ATTRIBUTE STRUCTURE - 5 TESTS
    // =========================================================

    tests.run("Default reference data is empty", []()
    {
        const ReferenceGrid grid;

        return
            grid.attributes.empty() &&
            grid.vertexCount() == 0 &&
            grid.lineCount() == 0;
    });

    tests.run("Reference grid contains 23 segments", []()
    {
        const auto grid = buildReferenceGrid();

        return grid.lineCount() == 23;
    });

    tests.run("Reference grid contains 46 vertices", []()
    {
        const auto grid = buildReferenceGrid();

        return grid.vertexCount() == 46;
    });

    tests.run("Reference grid attribute layout", []()
    {
        const auto grid = buildReferenceGrid();

        return
            ReferenceGrid::componentsPerVertex == 6 &&
            grid.attributes.size() == 276 &&
            grid.attributes.size() % 12 == 0;
    });

    tests.run("Expected GPU attribute storage size", []()
    {
        const auto grid = buildReferenceGrid();

        return
            grid.attributes.size() *
                sizeof(float) == 1104;
    });

    // =========================================================
    // ATTRIBUTE VALIDITY - 3 TESTS
    // =========================================================

    tests.run("All reference attributes are finite", []()
    {
        const auto grid = buildReferenceGrid();

        return std::all_of(
            grid.attributes.begin(),
            grid.attributes.end(),
            [](float value)
            {
                return std::isfinite(value);
            }
        );
    });

    tests.run("All colors belong to the normalized RGB range", []()
    {
        const auto grid = buildReferenceGrid();

        for (
            std::size_t i = 0;
            i < grid.vertexCount();
            ++i
        )
        {
            const auto color = colorAt(grid, i);

            for (const float component : color)
            {
                if (
                    !std::isfinite(component) ||
                    component < 0.0f ||
                    component > 1.0f
                )
                {
                    return false;
                }
            }
        }

        return true;
    });

    tests.run("Both endpoints of every line have equal colors", []()
    {
        const auto grid = buildReferenceGrid();

        for (
            std::size_t i = 0;
            i < grid.lineCount();
            ++i
        )
        {
            if (
                colorAt(grid, 2 * i) !=
                colorAt(grid, 2 * i + 1)
            )
            {
                return false;
            }
        }

        return true;
    });

    // =========================================================
    // SEGMENT INTEGRITY - 2 TESTS
    // =========================================================

    tests.run("Reference grid has no degenerate segments", []()
    {
        const auto grid = buildReferenceGrid();

        for (
            std::size_t i = 0;
            i < grid.lineCount();
            ++i
        )
        {
            if (
                positionAt(grid, 2 * i) ==
                positionAt(grid, 2 * i + 1)
            )
            {
                return false;
            }
        }

        return true;
    });

    tests.run("Reference grid has no duplicate segments", []()
    {
        const auto grid = buildReferenceGrid();

        // Check every pair, including reversed endpoint
        // order. This quadratic test is intentionally
        // independent of the production generation logic.
        for (
            std::size_t i = 0;
            i < grid.lineCount();
            ++i
        )
        {
            for (
                std::size_t j = i + 1;
                j < grid.lineCount();
                ++j
            )
            {
                if (sameSegment(
                    positionAt(grid, 2 * i),
                    positionAt(grid, 2 * i + 1),
                    positionAt(grid, 2 * j),
                    positionAt(grid, 2 * j + 1)
                ))
                {
                    return false;
                }
            }
        }

        return true;
    });

    // =========================================================
    // BOUNDING BOX - 3 TESTS
    // =========================================================

    tests.run("Reference bounds match expected dimensions", []()
    {
        return expectedBounds(
            buildReferenceGrid()
        );
    });

    tests.run("Reference bounds contain every vertex", []()
    {
        return containsAllVertices(
            buildReferenceGrid()
        );
    });

    tests.run("Reference bounds are geometrically tight", []()
    {
        return tightBounds(
            buildReferenceGrid()
        );
    });

    // =========================================================
    // XY GRID GEOMETRY AND COLORS - 4 TESTS
    // =========================================================

    tests.run("All X-parallel grid lines are present", []()
    {
        const auto grid = buildReferenceGrid();

        constexpr std::array<float, 10> coordinates{
            -50.0f, -40.0f, -30.0f,
            -20.0f, -10.0f,
             10.0f,  20.0f,  30.0f,
             40.0f,  50.0f
        };

        for (const float y : coordinates)
        {
            const auto& color =
                std::abs(y) == 50.0f
                    ? MAJOR_COLOR
                    : MINOR_COLOR;

            if (!containsLine(
                grid,
                {-50.0f, y, 0.0f},
                {50.0f, y, 0.0f},
                color
            ))
            {
                return false;
            }
        }

        return true;
    });

    tests.run("All Y-parallel grid lines are present", []()
    {
        const auto grid = buildReferenceGrid();

        constexpr std::array<float, 10> coordinates{
            -50.0f, -40.0f, -30.0f,
            -20.0f, -10.0f,
             10.0f,  20.0f,  30.0f,
             40.0f,  50.0f
        };

        for (const float x : coordinates)
        {
            const auto& color =
                std::abs(x) == 50.0f
                    ? MAJOR_COLOR
                    : MINOR_COLOR;

            if (!containsLine(
                grid,
                {x, -50.0f, 0.0f},
                {x, 50.0f, 0.0f},
                color
            ))
            {
                return false;
            }
        }

        return true;
    });

    tests.run("Exactly sixteen minor grid lines", []()
    {
        const auto grid = buildReferenceGrid();

        return
            countLinesWithColor(
                grid,
                MINOR_COLOR
            ) == 16;
    });

    tests.run("Exactly four major grid lines", []()
    {
        const auto grid = buildReferenceGrid();

        return
            countLinesWithColor(
                grid,
                MAJOR_COLOR
            ) == 4;
    });

    // =========================================================
    // CARTESIAN AXES - 3 TESTS
    // =========================================================

    tests.run("X axis has correct endpoints and red color", []()
    {
        const auto grid = buildReferenceGrid();

        return
            containsLine(
                grid,
                {-50.0f, 0.0f, 0.0f},
                {50.0f, 0.0f, 0.0f},
                X_COLOR
            ) &&
            countLinesWithColor(
                grid,
                X_COLOR
            ) == 1;
    });

    tests.run("Y axis has correct endpoints and green color", []()
    {
        const auto grid = buildReferenceGrid();

        return
            containsLine(
                grid,
                {0.0f, -50.0f, 0.0f},
                {0.0f, 50.0f, 0.0f},
                Y_COLOR
            ) &&
            countLinesWithColor(
                grid,
                Y_COLOR
            ) == 1;
    });

    tests.run("Positive Z axis has correct length and blue color", []()
    {
        const auto grid = buildReferenceGrid();

        return
            containsLine(
                grid,
                {0.0f, 0.0f, 0.0f},
                {0.0f, 0.0f, 50.0f},
                Z_COLOR
            ) &&
            countLinesWithColor(
                grid,
                Z_COLOR
            ) == 1;
    });

    // =========================================================
    // DETERMINISTIC GENERATION - 1 TEST
    // =========================================================

    tests.run("Reference generation is deterministic", []()
    {
        const auto first = buildReferenceGrid();
        const auto second = buildReferenceGrid();

        return
            first.attributes == second.attributes &&
            expectedBounds(first) &&
            expectedBounds(second);
    });

    return tests.finish();
}