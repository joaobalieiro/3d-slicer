#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <numbers>
#include <stdexcept>

#include "math/Quaternion.hpp"

using slicer::math::Matrix4;
using slicer::math::Quaternion;
using slicer::math::Vector3;

using slicer::math::identity;
using slicer::math::multiply;
using slicer::math::norm;
using slicer::math::rotationX;
using slicer::math::rotationY;
using slicer::math::rotationZ;
using slicer::math::transform;

namespace
{
    constexpr double PI = std::numbers::pi;
    constexpr double TEST_EPSILON = 1e-12;

    // Compare rotations instead of quaternion signs or Euler branches.
    bool matchesMatrix(const Matrix4& actual, const Matrix4& expected)
    {
        for (std::size_t i = 0; i < actual.elements().size(); ++i)
        {
            const double error =
                actual.elements()[i] - expected.elements()[i];

            if (!std::isfinite(error) || std::abs(error) > TEST_EPSILON)
            {
                return false;
            }
        }

        return true;
    }

    template<typename Callable>
    bool rejectsInput(Callable operation)
    {
        try
        {
            operation();
        }
        catch (const std::invalid_argument&)
        {
            return true;
        }

        return false;
    }
}

/** @brief Checks rotation conventions and numerical edge cases. */
int main()
{
    int total = 0;
    int failures = 0;

    const auto record = [&](const char* name, bool passed)
    {
        ++total;
        failures += !passed;

        auto& output = passed ? std::cout : std::cerr;
        output << (passed ? "[PASS] " : "[FAIL] ") << name << '\n';
    };

    try
    {
        record(
            "Identity rotation",
            matchesMatrix(Quaternion{}.toMatrix(), identity())
        );

        const double large = std::numeric_limits<double>::max();
        const double tiny = std::numeric_limits<double>::denorm_min();

        const Quaternion positive(large, 0, 0, large);
        const Quaternion negative(-tiny, 0, 0, -tiny);
        const Matrix4 quarterTurn = rotationZ(PI / 2.0);

        record(
            "Extreme magnitudes and equivalent signs",
            matchesMatrix(positive.toMatrix(), quarterTurn) &&
            matchesMatrix(negative.toMatrix(), quarterTurn)
        );

        const auto x = Quaternion::fromAxisAngle({2, 0, 0}, PI);
        const auto z = Quaternion::fromAxisAngle({0, 0, 3}, PI / 2.0);

        record(
            "World-axis composition",
            matchesMatrix(
                z.compose(x).toMatrix(),
                multiply(quarterTurn, rotationX(PI))
            )
        );

        const Vector3 angles{0.3, -0.6, 1.2};
        const auto q = Quaternion::fromEuler(angles);

        const Matrix4 expected = multiply(
            rotationZ(angles.z),
            multiply(rotationY(angles.y), rotationX(angles.x))
        );

        const auto rebuilt = Quaternion::fromEuler(q.toEuler());

        record(
            "Euler order and reconstruction",
            matchesMatrix(q.toMatrix(), expected) &&
            matchesMatrix(rebuilt.toMatrix(), expected)
        );

        const auto rotated = transform(q.toMatrix(), {3, 4, 0, 0});
        const double length = norm({rotated.x, rotated.y, rotated.z});

        record(
            "Inverse and length preservation",
            matchesMatrix(q.inverse().compose(q).toMatrix(), identity()) &&
            std::abs(length - 5.0) <= TEST_EPSILON
        );

        for (const double pitch : {-PI / 2.0, PI / 2.0})
        {
            const auto pole = Quaternion::fromEuler({0.4, pitch, -0.7});
            const Vector3 recovered = pole.toEuler();
            const auto restored = Quaternion::fromEuler(recovered);

            record(
                pitch < 0 ? "Negative gimbal lock" : "Positive gimbal lock",
                recovered.x == 0.0 &&
                matchesMatrix(restored.toMatrix(), pole.toMatrix())
            );
        }

        const double infinity = std::numeric_limits<double>::infinity();

        record(
            "Reject invalid rotations",
            rejectsInput([] { Quaternion(0, 0, 0, 0); }) &&
            rejectsInput([] { Quaternion::fromAxisAngle({}, 1.0); }) &&
            rejectsInput([&] { Quaternion::fromEuler({0, infinity, 0}); })
        );
    }
    catch (const std::exception& error)
    {
        std::cerr << "[FAIL] Unexpected exception: " << error.what() << '\n';
        return EXIT_FAILURE;
    }

    std::cout << "\nTotal tests: " << total << '\n';
    std::cout << "Passed: " << total - failures << '\n';
    std::cout << "Failed: " << failures << '\n';

    return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}