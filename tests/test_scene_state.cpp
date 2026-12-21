#include <limits>
#include <stdexcept>

#include "ImportTestSupport.hpp"
#include "scene/SceneState.hpp"

int main()
{
    using slicer::scene::SceneState;
    using Limits = std::numeric_limits<double>;

    slicer::tests::TestRunner tests;

    tests.run("New session has no limits or plate", []()
    {
        const SceneState scene;
        return !scene.printVolume() && !scene.plateBounds();
    });

    tests.run("Invalid first edit leaves the session empty", []()
    {
        SceneState scene;
        try
        {
            scene.applyPrintVolume({1, 1, 0});
        }
        catch (const std::invalid_argument&)
        {
            return !scene.printVolume() && !scene.plateBounds();
        }
        return false;
    });

    tests.run("Replacing XY updates the footprint without a model", []()
    {
        SceneState scene;
        scene.applyPrintVolume({200, 120, 150});
        scene.applyPrintVolume({80, 50, 100});
        const auto box = scene.plateBounds().value();
        return box.maximum.x == 40 && box.minimum.y == -25 &&
               scene.printVolume().value().dimensions().z == 100;
    });

    tests.run("Height changes the ceiling and preserves the plate", []()
    {
        SceneState scene;
        const slicer::geometry::AABB part{{-1, -1, 0}, {1, 1, 150}};
        scene.applyPrintVolume({200, 120, 150});
        const bool fits = scene.printVolume().value().check(part).inside();
        scene.applyPrintVolume({200, 120, 149});
        const auto box = scene.plateBounds().value();
        return fits && scene.printVolume().value().check(part).aboveTop &&
               box.maximum.x == 100 && box.maximum.y == 60 &&
               box.minimum.z == 0 && box.maximum.z == 0;
    });

    const auto preservesLimits = [](slicer::math::Vector3 input)
    {
        SceneState scene;
        scene.applyPrintVolume({200, 120, 150});
        try
        {
            scene.applyPrintVolume(input);
        }
        catch (const std::invalid_argument&)
        {
            const auto size = scene.printVolume().value().dimensions();
            const auto box = scene.plateBounds().value();
            return size.x == 200 && size.y == 120 && size.z == 150 &&
                   box.maximum.x == 100 && box.maximum.y == 60;
        }
        return false;
    };

    tests.run("Zero width preserves limits", [&]()
    {
        return preservesLimits({0, 10, 20});
    });

    tests.run("Negative depth preserves limits", [&]()
    {
        return preservesLimits({10, -1, 20});
    });

    tests.run("Infinite height preserves limits", [&]()
    {
        return preservesLimits({10, 20, Limits::infinity()});
    });

    tests.run("NaN width preserves limits", [&]()
    {
        return preservesLimits({Limits::quiet_NaN(), 10, 20});
    });

    tests.run("Underflow of a half span preserves limits", [&]()
    {
        return preservesLimits({10, Limits::denorm_min(), 20});
    });

    tests.run("Clear twice and configure again", []()
    {
        SceneState scene;
        scene.applyPrintVolume({200, 120, 150});
        scene.clearPrintVolume();
        scene.clearPrintVolume();
        const bool empty = !scene.printVolume() && !scene.plateBounds();
        scene.applyPrintVolume({20, 30, 40});
        return empty && scene.plateBounds().value().maximum.y == 15;
    });

    return tests.finish();
}