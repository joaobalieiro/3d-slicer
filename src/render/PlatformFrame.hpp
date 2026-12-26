#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>

#include "GridProjection.hpp"
#include "ReferenceLayout.hpp"
#include "geometry/MeshGeometry.hpp"
#include "scene/PrintVolume.hpp"

namespace slicer::render
{
    /** @brief Shader inputs in grid units and an optional Z-axis transform. */
    struct PlatformFrame
    {
        using Vec = std::array<float, 3>;

        Vec eye;
        Vec forward;
        Vec horizontal;
        Vec vertical;

        std::array<float, 2> phase;
        std::array<float, 4> plate{1, 1, -1, -1};

        // Relative Z positions of the visual underside
        // and the configured build ceiling.
        std::array<float, 2> levels{};

        float blend;

        std::optional<math::Matrix4> zView;
    };

    /**
     * @brief Prepares visual references without allocating GPU resources.
     *
     * @param eye Camera position in world mm.
     * @param view Rigid view matrix for this eye.
     * @param projection Symmetric perspective used for the mesh.
     * @param distance Camera target distance in mm.
     * @param height Physical viewport height in pixels.
     * @param volume Optional applied dimensions in world mm.
     *
     * @return Grid uniforms and a view transform for a unit Z segment.
     *
     * @throws std::invalid_argument For invalid camera parameters.
     * @throws std::overflow_error For unrepresentable frame data.
     *
     * Constant storage and one iteration per grid level.
     */
    [[nodiscard]] inline PlatformFrame preparePlatformFrame(
        math::Vector3 eye,
        const math::Matrix4& view,
        const math::Matrix4& projection,
        double distance,
        int height,
        const std::optional<scene::PrintVolume>& volume
    )
    {
        const auto rays =
            makeGridProjection(eye, view, projection);

        const auto layout =
            makeReferenceLayout(view, projection, distance, height);

        const double step = layout.minorMm;

        const auto gpu = [](double x)
        {
            if (
                !std::isfinite(x) ||
                std::abs(x) >
                    (std::numeric_limits<float>::max)()
            )
            {
                throw std::overflow_error(
                    "Grid coefficient exceeds float range."
                );
            }

            return static_cast<float>(x);
        };

        const auto vector = [&](math::Vector3 v)
        {
            return PlatformFrame::Vec{
                gpu(v.x),
                gpu(v.y),
                gpu(v.z)
            };
        };

        PlatformFrame out{};

        out.eye = vector({
            eye.x / step,
            eye.y / step,
            eye.z / step
        });

        out.forward = vector(rays.forward);
        out.horizontal = vector(rays.horizontal);
        out.vertical = vector(rays.vertical);

        // Keep the pattern anchored to the origin during long pans.
        const double period = 5.0 * layout.majorMm;

        out.phase = {
            gpu(std::remainder(eye.x, period) / step),
            gpu(std::remainder(eye.y, period) / step)
        };

        if (volume)
        {
            // Only the side of a distant boundary matters to the shader.
            const auto edge = [step](double limit, double origin)
            {
                constexpr double cap =
                    (std::numeric_limits<float>::max)();

                return static_cast<float>(
                    std::clamp(
                        (limit - origin) / step,
                        -cap,
                        cap
                    )
                );
            };

            const auto plate =
                scene::buildPlateBounds(*volume);

            const auto size =
                volume->dimensions();

            // Visual thickness extends below the printable bed.
            // It has no influence on placement or slicing.
            const double thickness =
                0.06 * (std::min)(size.x, size.y);

            out.plate = {
                edge(plate.minimum.x, eye.x),
                edge(plate.minimum.y, eye.y),
                edge(plate.maximum.x, eye.x),
                edge(plate.maximum.y, eye.y)
            };

            out.levels = {
                edge(-thickness, eye.z),
                edge(size.z, eye.z)
            };
        }

        // Cross-fade to the next level before the spacing changes.
        const double target =
            (distance / height) * (64.0 / projection(1, 1));

        out.blend = gpu(
            std::clamp(
                (target / step - 0.65) / 0.35,
                0.0,
                1.0
            )
        );

        if (const auto& z = layout.axes[2])
        {
            auto model = math::identity();

            model(2, 2) = z->last - z->first;
            model(2, 3) = z->first;

            out.zView = math::multiply(view, model);
        }

        return out;
    }
}