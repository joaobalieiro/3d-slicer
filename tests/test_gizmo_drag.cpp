#include "ui/GizmoDrag.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <numbers>

namespace
{
    // Minimal logical pixel type for headless interaction tests.
    struct Point
    {
        double u = 0;
        double v = 0;
        double x() const { return u; }
        double y() const { return v; }
        Point operator-(Point p) const { return {u - p.u, v - p.v}; }
        Point operator*(double k) const { return {u * k, v * k}; }
        static double dotProduct(Point a, Point b)
        {
            return a.u * b.u + a.v * b.v;
        }
    };
}

int main()
{
    int total = 0;
    int failures = 0;
    const auto record = [&](const char* name, bool ok)
    {
        ++total;
        failures += !ok;
        std::cout << (ok ? "[PASS] " : "[FAIL] ") << name << '\n';
    };

    slicer::interaction::AxisDrag<Point> axis{0, {1, 0}, 10, 0, 2};
    record("Signed axis distance", axis.displacementMm({-4, 8}) == -20.0);
    record("Orthogonal motion", axis.displacementMm({0, 8}) == 0.0);
    axis.axisDepth = 1;
    record("Vanishing point rejected", !axis.displacementMm({-2, 0}));
    record("Non-finite delta rejected",
           !axis.displacementMm({std::numeric_limits<double>::infinity(), 0}));

    constexpr double pi = std::numbers::pi;
    slicer::interaction::RotationDrag<Point> ring{};
    ring.cosineRow = {1, 0};
    ring.sineRow = {0, 1};
    ring.lastPosition = {20, 0};
    record("Pivot rejected", !ring.angleAt({0, 0}));
    record("Segment crosses pivot", ring.crossesPivot({-20, 0}));
    record("Quarter turn misses pivot", !ring.crossesPivot({0, 20}));
    const auto quarter = ring.displacementRadians({0, 20});
    record("Quarter turn", quarter && std::abs(*quarter - pi / 2) < 1e-12);
    ring.accumulatedAngle = pi;
    const auto continuous = ring.displacementRadians({-20, -1});
    record("Unwrap past 180 degrees", continuous && *continuous > pi);
    ring.accumulatedAngle = 2 * pi;
    const auto full = ring.displacementRadians({20, 0});
    record("Preserve completed turn", full && std::abs(*full - 2 * pi) < 1e-12);

    std::cout << "Total tests: " << total << "\nPassed: " << total - failures
              << "\nFailed: " << failures << '\n';
    return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
