#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>

#include "math/Vector.hpp"

using slicer::math::Vector3;
using slicer::math::dot;
using slicer::math::add;
using slicer::math::subtract;
using slicer::math::scale;
using slicer::math::cross;
using slicer::math::squaredNorm;
using slicer::math::norm;
using slicer::math::normalize;

// Default absolute tolerance for small-scale dimensionless tests.
// Extreme magnitudes require explicitly defined tolerances.
constexpr double TEST_EPSILON = 1e-9;

bool withinTolerance(
    double result,
    double expected,
    double tolerance = TEST_EPSILON
)
{
    return std::isfinite(result) &&
           std::abs(result - expected) <= tolerance;
}

bool testScalar(
    const char* name,
    double result,
    double expected,
    double tolerance = TEST_EPSILON
)
{
    const bool passed =
        withinTolerance(result, expected, tolerance);

    auto& output = passed ? std::cout : std::cerr;

    output << (passed ? "[PASS] " : "[FAIL] ")
           << name
           << " | Result: " << result;

    if (!passed)
    {
        output << " | Expected: " << expected;
    }

    output << '\n';

    return passed;
}

void printVector(std::ostream& output, const Vector3& v)
{
    output << '('
           << v.x << ", "
           << v.y << ", "
           << v.z << ')';
}

bool testVector(
    const char* name,
    const Vector3& result,
    const Vector3& expected,
    double tolerance = TEST_EPSILON
)
{
    const bool passed =
        withinTolerance(result.x, expected.x, tolerance) &&
        withinTolerance(result.y, expected.y, tolerance) &&
        withinTolerance(result.z, expected.z, tolerance);

    auto& output = passed ? std::cout : std::cerr;

    output << (passed ? "[PASS] " : "[FAIL] ")
           << name
           << " | Result: ";

    printVector(output, result);

    if (!passed)
    {
        output << " | Expected: ";
        printVector(output, expected);
    }

    output << '\n';

    return passed;
}

bool testNormalize(
    const char* name,
    const Vector3& v,
    const Vector3& expected
)
{
    const auto result = normalize(v);

    if (!result)
    {
        std::cerr << "[FAIL] " << name
                  << " | Unexpected rejection\n";

        return false;
    }

    // The normalized vector must have unit magnitude.
    if (!withinTolerance(norm(*result), 1.0))
    {
        std::cerr << "[FAIL] " << name
                  << " | Result is not a unit vector\n";

        return false;
    }

    return testVector(name, *result, expected);
}

bool testInvalidNormalize(
    const char* name,
    const Vector3& v
)
{
    const bool passed = !normalize(v).has_value();

    auto& output = passed ? std::cout : std::cerr;

    output << (passed ? "[PASS] " : "[FAIL] ")
           << name
           << (passed
               ? " | Normalization rejected\n"
               : " | Unexpected normalization result\n");

    return passed;
}

/**
 * @brief Validates fundamental three-dimensional vector operations.
 *
 * Uses independently calculated dimensionless reference values.
 * Includes tests for extreme magnitudes and invalid normalization.
 *
 * @return EXIT_SUCCESS if all tests pass; EXIT_FAILURE otherwise.
 */
int main()
{
    int total = 0;
    int failures = 0;

    const auto record = [&](bool passed)
    {
        ++total;
        failures += !passed;
    };

    // =========================================================
    // DOT PRODUCT
    // =========================================================

    record(testScalar(
        "Standard dot product",
        dot({1, 2, 3}, {4, 5, 6}),
        32.0
    ));

    record(testScalar(
        "Orthogonal vectors",
        dot({1, 0, 0}, {0, 1, 0}),
        0.0
    ));

    record(testScalar(
        "Identical vectors",
        dot({1, 2, 3}, {1, 2, 3}),
        14.0
    ));

    record(testScalar(
        "Opposite vectors",
        dot({1, 2, 3}, {-1, -2, -3}),
        -14.0
    ));

    record(testScalar(
        "Zero vector",
        dot({0, 0, 0}, {4, 5, 6}),
        0.0
    ));

    record(testScalar(
        "Decimal coordinates",
        dot({0.5, 1.5, 2.5}, {2, 2, 2}),
        9.0
    ));

    // =========================================================
    // VECTOR ADDITION
    // =========================================================

    record(testVector(
        "Standard vector addition",
        add({1, 2, 3}, {4, 5, 6}),
        {5, 7, 9}
    ));

    record(testVector(
        "Commutative vector addition",
        add({4, 5, 6}, {1, 2, 3}),
        {5, 7, 9}
    ));

    record(testVector(
        "Mixed-sign vector addition",
        add({-3, 5, -2}, {1, -4, 7}),
        {-2, 1, 5}
    ));

    record(testVector(
        "Right additive identity",
        add({1, 2, 3}, {0, 0, 0}),
        {1, 2, 3}
    ));

    record(testVector(
        "Left additive identity",
        add({0, 0, 0}, {1, 2, 3}),
        {1, 2, 3}
    ));

    record(testVector(
        "Additive inverse",
        add({1, 2, 3}, {-1, -2, -3}),
        {0, 0, 0}
    ));

    record(testVector(
        "Addition of identical vectors",
        add({1, 2, 3}, {1, 2, 3}),
        {2, 4, 6}
    ));

    record(testVector(
        "Decimal vector addition",
        add({0.1, 0.2, 0.3}, {0.2, 0.3, 0.4}),
        {0.3, 0.5, 0.7}
    ));

    const Vector3 u{1, 2, 3};
    const Vector3 v{4, 5, 6};
    const Vector3 w{-2, 1, -3};

    record(testVector(
        "Left-associated vector addition",
        add(add(u, v), w),
        {3, 8, 6}
    ));

    record(testVector(
        "Right-associated vector addition",
        add(u, add(v, w)),
        {3, 8, 6}
    ));

    // =========================================================
    // VECTOR SUBTRACTION
    // =========================================================

    record(testVector(
        "Standard vector subtraction",
        subtract({7, 2, -3}, {4, 5, -1}),
        {3, -3, -2}
    ));

    record(testVector(
        "Reversed vector subtraction",
        subtract({4, 5, -1}, {7, 2, -3}),
        {-3, 3, 2}
    ));

    record(testVector(
        "Subtracting zero",
        subtract({1, 2, 3}, {0, 0, 0}),
        {1, 2, 3}
    ));

    record(testVector(
        "Subtracting from zero",
        subtract({0, 0, 0}, {1, 2, 3}),
        {-1, -2, -3}
    ));

    record(testVector(
        "Subtraction of identical vectors",
        subtract({1, 2, 3}, {1, 2, 3}),
        {0, 0, 0}
    ));

    record(testVector(
        "Subtraction of opposite vectors",
        subtract({1, 2, 3}, {-1, -2, -3}),
        {2, 4, 6}
    ));

    record(testVector(
        "Decimal vector subtraction",
        subtract({0.3, 0.5, 0.7}, {0.2, 0.3, 0.4}),
        {0.1, 0.2, 0.3}
    ));

    record(testVector(
        "Displacement between positions",
        subtract({15, 10, 20}, {10, 20, 5}),
        {5, -10, 15}
    ));

    // =========================================================
    // SCALAR MULTIPLICATION
    // =========================================================

    record(testVector(
        "Positive scalar multiplication",
        scale({1, 2, 3}, 2.0),
        {2, 4, 6}
    ));

    record(testVector(
        "Negative scalar multiplication",
        scale({1, 2, 3}, -2.0),
        {-2, -4, -6}
    ));

    record(testVector(
        "Multiplication by zero",
        scale({1, 2, 3}, 0.0),
        {0, 0, 0}
    ));

    record(testVector(
        "Multiplicative identity",
        scale({1, 2, 3}, 1.0),
        {1, 2, 3}
    ));

    record(testVector(
        "Vector direction reversal",
        scale({1, 2, 3}, -1.0),
        {-1, -2, -3}
    ));

    record(testVector(
        "Scaling the zero vector",
        scale({0, 0, 0}, 5.0),
        {0, 0, 0}
    ));

    record(testVector(
        "Fractional scalar multiplication",
        scale({2, -4, 6}, 0.5),
        {1, -2, 3}
    ));

    record(testVector(
        "Decimal scalar multiplication",
        scale({3, -7, 2}, 0.1),
        {0.3, -0.7, 0.2}
    ));

    // =========================================================
    // CROSS PRODUCT
    // =========================================================

    record(testVector(
        "Standard cross product",
        cross(u, v),
        {-3, 6, -3}
    ));

    record(testVector(
        "Reversed cross product",
        cross(v, u),
        {3, -6, 3}
    ));

    record(testVector(
        "Cross product of X and Y axes",
        cross({1, 0, 0}, {0, 1, 0}),
        {0, 0, 1}
    ));

    record(testVector(
        "Cross product of Y and Z axes",
        cross({0, 1, 0}, {0, 0, 1}),
        {1, 0, 0}
    ));

    record(testVector(
        "Cross product of Z and X axes",
        cross({0, 0, 1}, {1, 0, 0}),
        {0, 1, 0}
    ));

    record(testVector(
        "Parallel vectors cross product",
        cross(u, {2, 4, 6}),
        {0, 0, 0}
    ));

    record(testVector(
        "Antiparallel vectors cross product",
        cross(u, {-2, -4, -6}),
        {0, 0, 0}
    ));

    record(testVector(
        "Identical vectors cross product",
        cross(u, u),
        {0, 0, 0}
    ));

    record(testVector(
        "Zero vector cross product",
        cross({0, 0, 0}, u),
        {0, 0, 0}
    ));

    record(testVector(
        "Fractional cross product",
        cross({0.5, 1, 0}, {0, 0.5, 2}),
        {2, -1, 0.25}
    ));

    const Vector3 normal = cross(u, v);

    record(testScalar(
        "Cross product orthogonality to first vector",
        dot(u, normal),
        0.0
    ));

    record(testScalar(
        "Cross product orthogonality to second vector",
        dot(v, normal),
        0.0
    ));

    // =========================================================
    // SQUARED EUCLIDEAN NORM
    // =========================================================

    record(testScalar(
        "Standard squared norm",
        squaredNorm(u),
        14.0
    ));

    record(testScalar(
        "Squared norm of zero vector",
        squaredNorm({0, 0, 0}),
        0.0
    ));

    record(testScalar(
        "Squared norm of negative vector",
        squaredNorm({-1, -2, -3}),
        14.0
    ));

    record(testScalar(
        "Squared norm of unit vector",
        squaredNorm({0, 1, 0}),
        1.0
    ));

    record(testScalar(
        "Fractional squared norm",
        squaredNorm({0.5, 1.5, 2.5}),
        8.75
    ));

    record(testScalar(
        "Three-dimensional squared norm",
        squaredNorm({3, 4, 12}),
        169.0
    ));

    // =========================================================
    // EUCLIDEAN NORM
    // =========================================================

    record(testScalar(
        "Standard Euclidean norm",
        norm({3, 4, 12}),
        13.0
    ));

    record(testScalar(
        "Norm of zero vector",
        norm({0, 0, 0}),
        0.0
    ));

    record(testScalar(
        "Norm of negative vector",
        norm({-3, -4, -12}),
        13.0
    ));

    record(testScalar(
        "Norm of unit vector",
        norm({0, 0, 1}),
        1.0
    ));

    record(testScalar(
        "Fractional Euclidean norm",
        norm({0.3, 0.4, 0}),
        0.5
    ));

    // Explicit tolerances prevent incorrect acceptance
    // of overflow or underflow for extreme magnitudes.
    record(testScalar(
        "Norm of large vector",
        norm({3e200, 4e200, 0}),
        5e200,
        5e188
    ));

    record(testScalar(
        "Norm of small vector",
        norm({3e-200, 4e-200, 0}),
        5e-200,
        5e-212
    ));

    record(testScalar(
        "Norm of negative axis vector",
        norm({-7, 0, 0}),
        7.0
    ));

    // =========================================================
    // VECTOR NORMALIZATION
    // =========================================================

    const double largest =
        std::numeric_limits<double>::max();

    const double smallest =
        std::numeric_limits<double>::denorm_min();

    const double infinity =
        std::numeric_limits<double>::infinity();

    const double nan =
        std::numeric_limits<double>::quiet_NaN();

    record(testNormalize(
        "Standard normalization",
        {3, 4, 0},
        {0.6, 0.8, 0}
    ));

    record(testNormalize(
        "Three-dimensional normalization",
        {2, -3, 6},
        {2.0 / 7.0, -3.0 / 7.0, 6.0 / 7.0}
    ));

    record(testNormalize(
        "Negative axis normalization",
        {-5, 0, 0},
        {-1, 0, 0}
    ));

    record(testNormalize(
        "Normalization of unit vector",
        {0, 0, 1},
        {0, 0, 1}
    ));

    record(testNormalize(
        "Normalization of small vector",
        {3e-200, 4e-200, 0},
        {0.6, 0.8, 0}
    ));

    record(testNormalize(
        "Normalization of large vector",
        {3e200, 4e200, 0},
        {0.6, 0.8, 0}
    ));

    record(testNormalize(
        "Normalization near maximum double",
        {largest, largest, 0},
        {0.7071067811865475, 0.7071067811865475, 0}
    ));

    record(testNormalize(
        "Normalization of subnormal vector",
        {smallest, 0, 0},
        {1, 0, 0}
    ));

    record(testInvalidNormalize(
        "Reject zero vector",
        {0, 0, 0}
    ));

    record(testInvalidNormalize(
        "Reject infinite vector",
        {1, infinity, 0}
    ));

    record(testInvalidNormalize(
        "Reject NaN vector",
        {1, 0, nan}
    ));

    // =========================================================
    // TEST SUMMARY
    // =========================================================

    std::cout << "\nTotal tests: " << total << '\n';
    std::cout << "Passed: " << total - failures << '\n';
    std::cout << "Failed: " << failures << '\n';

    return failures == 0
        ? EXIT_SUCCESS
        : EXIT_FAILURE;
}