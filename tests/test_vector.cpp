#include <iostream>
#include <cmath>
#include <cstdlib>

#include "math/Vector.hpp"

using slicer::math::Vector3;
using slicer::math::dot;

constexpr double EPSILON = 1e-9;

bool testDot(
    const char* testName,
    const Vector3& u,
    const Vector3& v,
    double expected
)
{
    const double result = dot(u, v);

    const double error = std::abs(result - expected);

    if (!(error <= EPSILON))
    {
        std::cerr << "[FAIL] " << testName
                  << " | Expected: " << expected
                  << " | Obtained: " << result
                  << '\n';

        return false;
    }

    std::cout << "[PASS] " << testName
              << " | Result: " << result
              << '\n';

    return true;
}

int main()
{
    int failures = 0;

    failures += !testDot(
        "Standard dot product",
        {1, 2, 3},
        {4, 5, 6},
        32.0
    );

    failures += !testDot(
        "Orthogonal vectors",
        {1, 0, 0},
        {0, 1, 0},
        0.0
    );

    failures += !testDot(
        "Identical vectors",
        {1, 2, 3},
        {1, 2, 3},
        14.0
    );

    failures += !testDot(
        "Opposite vectors",
        {1, 2, 3},
        {-1, -2, -3},
        -14.0
    );

    failures += !testDot(
        "Zero vector",
        {0, 0, 0},
        {4, 5, 6},
        0.0
    );

    failures += !testDot(
        "Decimal coordinates",
        {0.5, 1.5, 2.5},
        {2, 2, 2},
        9.0
    );

    std::cout << "\nTotal tests: 6\n";
    std::cout << "Passed: " << 6 - failures << '\n';
    std::cout << "Failed: " << failures << '\n';

    return failures == 0
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}