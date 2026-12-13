#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>

#include "math/Matrix.hpp"

namespace slicer::render
{
    /**
     * @brief Converts a double-precision transformation
     *        matrix into single-precision GPU coefficients.
     *
     * @param matrix Source homogeneous transformation matrix.
     * @return Sixteen float coefficients in column-major order.
     *
     * Preserves the original coefficient ordering expected
     * by OpenGL and GLSL column-vector transformations.
     *
     * Rejects non-finite coefficients and values outside
     * the representable float range before conversion.
     *
     * Successful conversion guarantees finite coefficients,
     * but not exact representation or rasterization accuracy.
     *
     * Independent of Qt, OpenGL and GPU resources.
     * Does not modify the source matrix.
     *
     * @throws std::overflow_error if a matrix coefficient
     *         exceeds the supported numerical range.
     *
     * Time complexity: O(1).
     * Auxiliary space complexity: O(1).
     */
    inline std::array<float, 16> toGpuMatrix(
        const math::Matrix4& matrix
    )
    {
        std::array<float, 16> result{};

        constexpr double limit =
            static_cast<double>(
                std::numeric_limits<float>::max()
            );

        const auto& elements = matrix.elements();

        for (
            std::size_t i = 0;
            i < elements.size();
            ++i
        )
        {
            const double value = elements[i];

            if (
                !std::isfinite(value) ||
                value > limit ||
                value < -limit
            )
            {
                throw std::overflow_error(
                    "Matrix coefficient exceeds the GPU float range."
                );
            }

            result[i] = static_cast<float>(value);
        }

        return result;
    }
}