#include <limits>
#include <numbers>
#include <stdexcept>

#include "ImportTestSupport.hpp"
#include "camera/OrbitCamera.hpp"
#include "geometry/Picking.hpp"
#include "render/GridProjection.hpp"

int main()
{
    using namespace slicer;
    using render::gridPointAt;
    using render::makeGridProjection;
    using tests::matchesVector;

    tests::TestRunner runner;
    const math::Vector3 eye{0, 0, 10};
    const auto view = math::lookAt(eye, {}, {0, 1, 0});
    const auto projection = math::perspective(
        std::numbers::pi / 2.0, 2.0, 1.0, 100.0
    );
    const auto grid = makeGridProjection(eye, view, projection);

    runner.run("Center hits the origin", [&]()
    {
        return matchesVector(gridPointAt(grid, 0, 0).value(), {});
    });

    runner.run("Wide viewport preserves both NDC signs", [&]()
    {
        return matchesVector(gridPointAt(grid, 1, 1).value(), {20, 10, 0}) &&
               matchesVector(gridPointAt(grid, -1, -1).value(), {-20, -10, 0});
    });

    runner.run("View from below", [&]()
    {
        const math::Vector3 below{0, 0, -10};
        const auto v = math::lookAt(below, {}, {0, 1, 0});
        const auto g = makeGridProjection(below, v, projection);
        return matchesVector(gridPointAt(g, 1, 0).value(), {-20, 0, 0});
    });

    runner.run("Horizon separates forward and backward hits", [&]()
    {
        const auto v = math::lookAt(eye, {1, 0, 10}, {0, 0, 1});
        const auto g = makeGridProjection(eye, v, projection);
        return !gridPointAt(g, 0, 0) && !gridPointAt(g, 0, 1) &&
               matchesVector(gridPointAt(g, 0, -0.5).value(), {20, 0, 0});
    });

    runner.run("Grazing ray extends beyond the mesh far plane", [&]()
    {
        const auto v = math::lookAt(eye, {1, 0, 10}, {0, 0, 1});
        const auto g = makeGridProjection(eye, v, projection);
        const auto hit = gridPointAt(g, 0, -1e-8).value();
        return tests::matchesScalar(hit.x / 1e9, 1.0) && hit.z == 0;
    });

    runner.run("Eye on the plane has no unique forward hit", [&]()
    {
        const auto g = makeGridProjection({}, math::identity(), projection);
        return !gridPointAt(g, 0, 0);
    });

    runner.run("Invalid screen coordinates are rejected", [&]()
    {
        const double nan = std::numeric_limits<double>::quiet_NaN();
        return !gridPointAt(grid, nan, 0) && !gridPointAt(grid, 0, 1.01);
    });

    runner.run("Zero focal scale is rejected", [&]()
    {
        auto invalid = projection;
        invalid(0, 0) = 0;
        try
        {
            (void)makeGridProjection(eye, view, invalid);
        }
        catch (const std::invalid_argument&)
        {
            return true;
        }
        return false;
    });

    runner.run("Grid follows horizontal pan and extreme zoom", []()
    {
        camera::OrbitCamera camera;
        camera.pan(1500, 0, 720);
        for (double steps : {0.0, 1000.0, -2000.0})
        {
            camera.zoom(steps);

            const auto g = makeGridProjection(
                camera.position(),
                camera.viewMatrix(),
                camera.projectionMatrix(1.5)
            );

            if (!matchesVector(gridPointAt(g, 0, 0).value(), camera.target()))
            {
                return false;
            }
        }
        return true;
    });

    runner.run("Off-center grid agrees with picking after orbit", []()
    {
        camera::OrbitCamera camera;
        camera.orbit(0.6, 0.3);

        const auto v = camera.viewMatrix();
        const auto p = camera.projectionMatrix(0.75);
        const auto g = makeGridProjection(camera.position(), v, p);

        const auto ray = geometry::makePickRay(0.3, -0.4, v, p);

        const double t = -ray.origin.z / ray.direction.z;

        const auto expected = math::add(
            ray.origin,
            math::scale(ray.direction, t)
        );

        return t >= 0 && t < ray.maxDistance &&
               matchesVector(gridPointAt(g, 0.3, -0.4).value(), expected);
    });

    return runner.finish();
}