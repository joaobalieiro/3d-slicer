#include <limits>
#include <numbers>
#include <stdexcept>

#include "ImportTestSupport.hpp"
#include "render/PlatformFrame.hpp"
#include "render/ReferenceLayout.hpp"

int main()
{
    using namespace slicer;
    using render::makeReferenceLayout;
    using tests::matchesScalar;

    tests::TestRunner tests;

    const auto view =
        math::lookAt({0, -10, 0}, {}, {0, 0, 1});

    const auto p =
        math::perspective(std::numbers::pi / 2, 2, 1, 100);

    const auto layout =
        makeReferenceLayout(view, p, 10, 200);

    tests.run("X reaches both side planes", [&]()
    {
        const auto x = layout.axes[0].value();

        return matchesScalar(x.first, -20) &&
               matchesScalar(x.last, 20);
    });

    tests.run("Y respects near and far clipping", [&]()
    {
        const auto y = layout.axes[1].value();

        return matchesScalar(y.first, -9) &&
               matchesScalar(y.last, 90);
    });

    tests.run("Z begins at the bed", [&]()
    {
        const auto z = layout.axes[2].value();

        return z.first == 0 &&
               matchesScalar(z.last, 10);
    });

    tests.run("Pan removes hidden axes and extends X", [&]()
    {
        const auto v = math::lookAt(
            {300, -10, 0},
            {300, 0, 0},
            {0, 0, 1}
        );

        const auto axes =
            makeReferenceLayout(v, p, 10, 200).axes;

        const auto x = axes[0].value();

        return matchesScalar(x.first, 280) &&
               matchesScalar(x.last, 320) &&
               !axes[1] &&
               !axes[2];
    });

    tests.run("Axis behind the eye is rejected", [&]()
    {
        const auto v = math::lookAt(
            {0, -10, 0},
            {0, -11, 0},
            {0, 0, 1}
        );

        const auto axes =
            makeReferenceLayout(v, p, 1, 200).axes;

        return !axes[0] && axes[1] && !axes[2];
    });

    tests.run("Base spacing is 10 and 50 mm", [&]()
    {
        return layout.minorMm == 10 &&
               layout.majorMm == 50;
    });

    tests.run("Zoom and framebuffer height select compatible levels", [&]()
    {
        const auto nearGrid =
            makeReferenceLayout(view, p, 2, 200);

        const auto farGrid =
            makeReferenceLayout(view, p, 50, 200);

        const auto tallGrid =
            makeReferenceLayout(view, p, 10, 1000);

        return nearGrid.minorMm == 2 &&
               farGrid.minorMm == 50 &&
               tallGrid.minorMm == nearGrid.minorMm;
    });

    tests.run("Zero height is rejected", [&]()
    {
        try
        {
            (void)makeReferenceLayout(view, p, 10, 0);
        }
        catch (const std::invalid_argument&)
        {
            return true;
        }

        return false;
    });

    tests.run("Overflowing scale is rejected", [&]()
    {
        try
        {
            (void)makeReferenceLayout(
                view,
                p,
                (std::numeric_limits<double>::max)(),
                1
            );
        }
        catch (const std::overflow_error&)
        {
            return true;
        }

        return false;
    });

    using render::preparePlatformFrame;

    tests.run("No volume leaves an empty plate interval", [&]()
    {
        const auto f = preparePlatformFrame(
            {0, -10, 0},
            view,
            p,
            10,
            200,
            std::nullopt
        );

        return f.plate[0] > f.plate[2] &&
               f.plate[1] > f.plate[3];
    });

    tests.run("Plate edges follow the camera in grid units", [&]()
    {
        const scene::PrintVolume bed({
            200,
            120,
            150
        });

        const auto f = preparePlatformFrame(
            {0, -10, 0},
            view,
            p,
            10,
            200,
            bed
        );

        return f.plate ==
            std::array<float, 4>{-10, -5, 10, 7};
    });

    tests.run("Unit Z maps to the clipped world interval", [&]()
    {
        const auto f = preparePlatformFrame(
            {0, -10, 0},
            view,
            p,
            10,
            200,
            std::nullopt
        );

        const auto end = math::transformPoint(
            f.zView.value(),
            {0, 0, 1}
        );

        return tests::matchesVector(
            end,
            {0, 10, -10}
        );
    });

    tests.run("Full grid period preserves phase after pan", [&]()
    {
        const auto v = math::lookAt(
            {250, -10, 0},
            {250, 0, 0},
            {0, 0, 1}
        );

        const auto f = preparePlatformFrame(
            {250, -10, 0},
            v,
            p,
            10,
            200,
            std::nullopt
        );

        return f.phase[0] == 0 &&
               f.phase[1] == -1 &&
               !f.zView;
    });

    tests.run("Display thickness stays below the bed", [&]()
    {
        const scene::PrintVolume volume({200, 120, 150});

        const auto f = preparePlatformFrame(
            {0, -10, 0},
            view,
            p,
            10,
            200,
            volume
        );

        return matchesScalar(f.levels[0], -0.72, 1e-6) &&
               f.levels[1] == 15 &&
               scene::buildPlateBounds(volume).minimum.z == 0;
    });

    tests.run("Changing height moves only the ceiling", [&]()
    {
        const auto a = preparePlatformFrame(
            {0, -10, 0},
            view,
            p,
            10,
            200,
            scene::PrintVolume({200, 120, 150})
        );

        const auto b = preparePlatformFrame(
            {0, -10, 0},
            view,
            p,
            10,
            200,
            scene::PrintVolume({200, 120, 80})
        );

        return a.plate == b.plate &&
               a.levels[0] == b.levels[0] &&
               a.levels[1] == 15 &&
               b.levels[1] == 8;
    });

    return tests.finish();
}