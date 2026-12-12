#include <iostream>
#include <cmath>
#include <cstdlib>

#include "math/Vector.hpp"

using slicer::math::Vector3;
using slicer::math::dot;

// Absolute tolerance for the current small-scale numerical tests.
// Its units must match those of the expected dot product.
// Future geometric algorithms may require scale-dependent tolerances.
constexpr double EPSILON = 1e-9;

/**
 * @brief Validates the numerical result of a dot product.
 *
 * @param testName Identifier used in the test output.
 * @param u First input vector.
 * @param v Second input vector.
 * @param expected Reference result, calculated independently.
 *                 Must use the same units as dot(u, v).
 *
 * @return True if the absolute error is within EPSILON,
 *         or false otherwise.
 */
bool testDot(
    const char* testName,
    const Vector3& u,
    const Vector3& v,
    double expected
)
{
    const double result = dot(u, v);
    const double error = std::abs(result - expected);

    // Negating the acceptance condition also rejects NaN values,
    // which would not be detected by a simple error > EPSILON check.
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

/**
 * @brief Validates fundamental properties of the Euclidean dot product.
 *
 * All input vectors in this test suite are dimensionless.
 * Reference values are defined independently of the implementation.
 *
 * @return EXIT_SUCCESS if all tests pass, or EXIT_FAILURE otherwise.
 *         CTest uses this exit code to determine the test status.
 */
int main()
{
    int failures = 0;

    // General case: verifies the component-wise product and summation.
    failures += !testDot(
        "Standard dot product",
        {1, 2, 3},
        {4, 5, 6},
        32.0
    );

    // Orthogonality: dot(u, v) = 0 for perpendicular vectors.
    failures += !testDot(
        "Orthogonal vectors",
        {1, 0, 0},
        {0, 1, 0},
        0.0
    );

    // Positive definiteness: dot(u, u) = ||u||².
    failures += !testDot(
        "Identical vectors",
        {1, 2, 3},
        {1, 2, 3},
        14.0
    );

    // Opposite directions: dot(u, -u) = -||u||².
    failures += !testDot(
        "Opposite vectors",
        {1, 2, 3},
        {-1, -2, -3},
        -14.0
    );

    // Boundary case: the zero vector produces a zero dot product.
    failures += !testDot(
        "Zero vector",
        {0, 0, 0},
        {4, 5, 6},
        0.0
    );

    // Non-integer inputs: verifies support for fractional coordinates.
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