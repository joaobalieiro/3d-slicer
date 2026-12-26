#include <limits>

#include "ImportTestSupport.hpp"
#include "scene/PrintVolume.hpp"

int main()
{
    using slicer::scene::buildPlateBounds;
    using slicer::scene::PrintVolume;

    slicer::tests::TestRunner tests;
    const PrintVolume volume({200, 120, 150});
    const auto plate = buildPlateBounds(volume);

    tests.run("XY bounds and zero thickness", [&]()
    {
        return plate.minimum.x == -100 && plate.maximum.x == 100 &&
               plate.minimum.y == -60 && plate.maximum.y == 60 &&
               plate.minimum.z == 0 && plate.maximum.z == 0;
    });

    tests.run("Center and area in square millimeters", [&]()
    {
        const auto center = plate.center();
        const auto size = plate.dimensions();
        return center.x == 0 && center.y == 0 && center.z == 0 &&
               size.x * size.y == 24000;
    });

    tests.run("All plate edges lie inside the closed volume", [&]()
    {
        return volume.check(plate).inside();
    });

    tests.run("Fractional spans preserve half extents", []()
    {
        const auto box = buildPlateBounds(PrintVolume({7.5, 3.25, 1}));
        return box.minimum.x == -3.75 && box.maximum.x == 3.75 &&
               box.minimum.y == -1.625 && box.maximum.y == 1.625;
    });

    tests.run("Extreme spans require no area product", []()
    {
        const double large = (std::numeric_limits<double>::max)();
        const double small = (std::numeric_limits<double>::min)();
        const auto box = buildPlateBounds(PrintVolume({large, large, 1}));
        const auto tiny = buildPlateBounds(PrintVolume({small, small, 1}));
        return box.maximum.x == large * 0.5 && box.minimum.y == -large * 0.5 &&
               tiny.maximum.x > 0 && tiny.minimum.y < 0 &&
               tiny.dimensions().x == small;
    });

    return tests.finish();
}