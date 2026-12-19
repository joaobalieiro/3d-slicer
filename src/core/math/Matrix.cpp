#include "Matrix.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>

namespace slicer::math
{
    namespace
    {
        constexpr std::size_t MATRIX_ORDER = 4;

        // Camera-specific, dimensionless angular tolerance.
        constexpr double MIN_VIEW_SINE = 1e-12;

        std::size_t matrixIndex(
            std::size_t row,
            std::size_t column
        )
        {
            if (row >= MATRIX_ORDER ||
                column >= MATRIX_ORDER)
            {
                throw std::out_of_range(
                    "Matrix index is out of range."
                );
            }

            return column * MATRIX_ORDER + row;
        }

        bool isFinite(const Vector3& vector)
        {
            return std::isfinite(vector.x) &&
                   std::isfinite(vector.y) &&
                   std::isfinite(vector.z);
        }

        void requireFiniteVector(
            const Vector3& vector,
            const char* message
        )
        {
            if (!isFinite(vector))
            {
                throw std::invalid_argument(message);
            }
        }

        void requireFiniteAngle(double angle)
        {
            if (!std::isfinite(angle))
            {
                throw std::invalid_argument(
                    "Rotation angle must be finite."
                );
            }
        }

        double checkedResult(double value)
        {
            if (!std::isfinite(value))
            {
                throw std::overflow_error(
                    "Matrix calculation produced a non-finite result."
                );
            }

            return value;
        }

        // Dimensionless residual tolerance for 4x4
        // matrix inversion, based on machine precision.
        constexpr double INVERSE_RESIDUAL_TOLERANCE =
            64.0 * std::numeric_limits<double>::epsilon();

        void requireFiniteMatrix(const Matrix4& matrix)
        {
            for (const double value : matrix.elements())
            {
                if (!std::isfinite(value))
                {
                    throw std::invalid_argument(
                        "Matrix coefficients must be finite."
                    );
                }
            }
        }

        bool isAffine(const Matrix4& matrix)
        {
            return
                matrix(3, 0) == 0.0 &&
                matrix(3, 1) == 0.0 &&
                matrix(3, 2) == 0.0 &&
                matrix(3, 3) == 1.0;
        }

        void validateInverseProduct(
            const Matrix4& left,
            const Matrix4& right
        )
        {
            for (std::size_t row = 0;
                 row < MATRIX_ORDER;
                 ++row)
            {
                for (std::size_t column = 0;
                     column < MATRIX_ORDER;
                     ++column)
                {
                    std::array<double, MATRIX_ORDER>
                        products{};

                    double magnitudeScale = 1.0;

                    for (std::size_t k = 0;
                         k < MATRIX_ORDER;
                         ++k)
                    {
                        products[k] = checkedResult(
                            left(row, k) *
                            right(k, column)
                        );

                        magnitudeScale = std::max(
                            magnitudeScale,
                            std::abs(products[k])
                        );
                    }

                    double scaledSum = 0.0;
                    double scaledMagnitude = 0.0;

                    // Scale before accumulation to avoid
                    // overflow in the residual calculation.
                    for (const double product : products)
                    {
                        const double scaledProduct =
                            product / magnitudeScale;

                        scaledSum += scaledProduct;

                        scaledMagnitude +=
                            std::abs(scaledProduct);
                    }

                    const double expected =
                        row == column ? 1.0 : 0.0;

                    const double scaledExpected =
                        expected / magnitudeScale;

                    const double residual = std::abs(
                        scaledSum - scaledExpected
                    );

                    const double tolerance =
                        INVERSE_RESIDUAL_TOLERANCE *
                        std::max(
                            1.0,
                            scaledMagnitude + std::abs(scaledExpected)
                        );

                    if (residual > tolerance)
                    {
                        throw std::domain_error(
                            "Matrix inverse failed residual validation."
                        );
                    }
                }
            }
        }
    }

    // =========================================================
    // MATRIX STORAGE
    // =========================================================

    double& Matrix4::operator()(
        std::size_t row,
        std::size_t column
    )
    {
        return m_values[matrixIndex(row, column)];
    }

    double Matrix4::operator()(
        std::size_t row,
        std::size_t column
    ) const
    {
        return m_values[matrixIndex(row, column)];
    }

    const std::array<double, 16>&
    Matrix4::elements() const noexcept
    {
        return m_values;
    }

    // =========================================================
    // FUNDAMENTAL MATRIX OPERATIONS
    // =========================================================

    Matrix4 identity()
    {
        Matrix4 result;

        for (
            std::size_t i = 0;
            i < MATRIX_ORDER;
            ++i
        )
        {
            result(i, i) = 1.0;
        }

        return result;
    }

    Matrix4 multiply(
        const Matrix4& a,
        const Matrix4& b
    )
    {
        Matrix4 result;

        // Iterate over columns first to follow
        // the destination matrix storage order.
        for (
            std::size_t column = 0;
            column < MATRIX_ORDER;
            ++column
        )
        {
            for (
                std::size_t row = 0;
                row < MATRIX_ORDER;
                ++row
            )
            {
                double sum = 0.0;

                for (
                    std::size_t k = 0;
                    k < MATRIX_ORDER;
                    ++k
                )
                {
                    sum += a(row, k) * b(k, column);
                }

                result(row, column) = checkedResult(sum);
            }
        }

        return result;
    }

    Vector4 transform(
        const Matrix4& matrix,
        const Vector4& vector
    )
    {
        const std::array<double, 4> input{
            vector.x,
            vector.y,
            vector.z,
            vector.w
        };

        std::array<double, 4> output{};

        for (
            std::size_t row = 0;
            row < MATRIX_ORDER;
            ++row
        )
        {
            double sum = 0.0;

            for (
                std::size_t column = 0;
                column < MATRIX_ORDER;
                ++column
            )
            {
                sum += matrix(row, column) * input[column];
            }

            output[row] = checkedResult(sum);
        }

        return {
            output[0],
            output[1],
            output[2],
            output[3]
        };
    }

    Matrix4 transpose(const Matrix4& matrix)
    {
        requireFiniteMatrix(matrix);

        Matrix4 result;

        for (std::size_t column = 0;
             column < MATRIX_ORDER;
             ++column)
        {
            for (std::size_t row = 0;
                 row < MATRIX_ORDER;
                 ++row)
            {
                result(row, column) =
                    matrix(column, row);
            }
        }

        return result;
    }

    Matrix4 inverse(const Matrix4& matrix)
    {
        requireFiniteMatrix(matrix);

        constexpr std::size_t AUGMENTED_COLUMNS =
            2 * MATRIX_ORDER;

        std::array<
            std::array<double, AUGMENTED_COLUMNS>,
            MATRIX_ORDER
        > augmented{};

        // Construct the augmented matrix [A | I].
        for (std::size_t row = 0;
             row < MATRIX_ORDER;
             ++row)
        {
            for (std::size_t column = 0;
                 column < MATRIX_ORDER;
                 ++column)
            {
                augmented[row][column] =
                    matrix(row, column);

                augmented[row][column + MATRIX_ORDER] =
                    row == column ? 1.0 : 0.0;
            }
        }

        for (std::size_t column = 0;
             column < MATRIX_ORDER;
             ++column)
        {
            // Partial pivoting selects the largest
            // remaining absolute coefficient in the
            // current column.
            std::size_t pivotRow = column;

            double pivotMagnitude = std::abs(
                augmented[column][column]
            );

            for (std::size_t row = column + 1;
                 row < MATRIX_ORDER;
                 ++row)
            {
                const double candidateMagnitude =
                    std::abs(augmented[row][column]);

                if (candidateMagnitude > pivotMagnitude)
                {
                    pivotMagnitude = candidateMagnitude;
                    pivotRow = row;
                }
            }

            // A small nonzero pivot is not necessarily
            // singular: the matrix may represent a
            // valid transformation at a small scale.
            if (pivotMagnitude == 0.0)
            {
                throw std::domain_error(
                    "Matrix is singular."
                );
            }

            if (pivotRow != column)
            {
                std::swap(
                    augmented[pivotRow],
                    augmented[column]
                );
            }

            const double pivot =
                augmented[column][column];

            // Normalize the pivot row.
            //
            // Earlier columns have already been
            // eliminated and remain unchanged.
            for (std::size_t k = column + 1;
                 k < AUGMENTED_COLUMNS;
                 ++k)
            {
                augmented[column][k] = checkedResult(
                    augmented[column][k] / pivot
                );
            }

            augmented[column][column] = 1.0;

            // Eliminate the pivot column from all
            // other rows.
            for (std::size_t row = 0;
                 row < MATRIX_ORDER;
                 ++row)
            {
                if (row == column)
                {
                    continue;
                }

                const double factor =
                    augmented[row][column];

                if (factor == 0.0)
                {
                    continue;
                }

                for (std::size_t k = column + 1;
                     k < AUGMENTED_COLUMNS;
                     ++k)
                {
                    // Fused multiply-add reduces
                    // intermediate rounding during
                    // elementary row operations.
                    augmented[row][k] = checkedResult(
                        std::fma(
                            -factor,
                            augmented[column][k],
                            augmented[row][k]
                        )
                    );
                }

                augmented[row][column] = 0.0;
            }
        }

        Matrix4 result;

        // Extract the inverse from [I | A^-1].
        for (std::size_t row = 0;
             row < MATRIX_ORDER;
             ++row)
        {
            for (std::size_t column = 0;
                 column < MATRIX_ORDER;
                 ++column)
            {
                result(row, column) =
                    augmented[row][column + MATRIX_ORDER];
            }
        }

        // Validate both multiplication orders.
        validateInverseProduct(matrix, result);
        validateInverseProduct(result, matrix);

        return result;
    }

    Vector3 transformPoint(
        const Matrix4& matrix,
        const Vector3& point
    )
    {
        requireFiniteMatrix(matrix);

        requireFiniteVector(
            point,
            "Point coordinates must be finite."
        );

        const Vector4 homogeneous = transform(
            matrix,
            {point.x, point.y, point.z, 1.0}
        );

        if (homogeneous.w == 0.0)
        {
            throw std::domain_error(
                "Cannot divide by zero homogeneous w."
            );
        }

        // Divide each coordinate directly instead of
        // calculating 1 / w first, since the reciprocal
        // could overflow even when the quotient is finite.
        return {
            checkedResult(
                homogeneous.x / homogeneous.w
            ),
            checkedResult(
                homogeneous.y / homogeneous.w
            ),
            checkedResult(
                homogeneous.z / homogeneous.w
            )
        };
    }

    Vector3 transformDirection(
        const Matrix4& matrix,
        const Vector3& direction
    )
    {
        requireFiniteMatrix(matrix);

        requireFiniteVector(
            direction,
            "Direction components must be finite."
        );

        if (!isAffine(matrix))
        {
            throw std::invalid_argument(
                "Direction transformation requires an affine matrix."
            );
        }

        const Vector4 homogeneous = transform(
            matrix,
            {
                direction.x,
                direction.y,
                direction.z,
                0.0
            }
        );

        return {
            homogeneous.x,
            homogeneous.y,
            homogeneous.z
        };
    }

    // =========================================================
    // AFFINE TRANSFORMATIONS
    // =========================================================

    Matrix4 translation(const Vector3& offset)
    {
        requireFiniteVector(
            offset,
            "Translation offset must be finite."
        );

        Matrix4 result = identity();

        result(0, 3) = offset.x;
        result(1, 3) = offset.y;
        result(2, 3) = offset.z;

        return result;
    }

    Matrix4 scaling(const Vector3& factors)
    {
        requireFiniteVector(
            factors,
            "Scaling factors must be finite."
        );

        Matrix4 result = identity();

        result(0, 0) = factors.x;
        result(1, 1) = factors.y;
        result(2, 2) = factors.z;

        return result;
    }

    Matrix4 rotationX(double angleRadians)
    {
        requireFiniteAngle(angleRadians);

        const double cosine = std::cos(angleRadians);
        const double sine = std::sin(angleRadians);

        Matrix4 result = identity();

        result(1, 1) = cosine;
        result(1, 2) = -sine;
        result(2, 1) = sine;
        result(2, 2) = cosine;

        return result;
    }

    Matrix4 rotationY(double angleRadians)
    {
        requireFiniteAngle(angleRadians);

        const double cosine = std::cos(angleRadians);
        const double sine = std::sin(angleRadians);

        Matrix4 result = identity();

        result(0, 0) = cosine;
        result(0, 2) = sine;
        result(2, 0) = -sine;
        result(2, 2) = cosine;

        return result;
    }

    Matrix4 rotationZ(double angleRadians)
    {
        requireFiniteAngle(angleRadians);

        const double cosine = std::cos(angleRadians);
        const double sine = std::sin(angleRadians);

        Matrix4 result = identity();

        result(0, 0) = cosine;
        result(0, 1) = -sine;
        result(1, 0) = sine;
        result(1, 1) = cosine;

        return result;
    }

    // =========================================================
    // VIEW TRANSFORMATION
    // =========================================================

    Matrix4 lookAt(
        const Vector3& eye,
        const Vector3& target,
        const Vector3& up
    )
    {
        if (!isFinite(eye) ||
            !isFinite(target) ||
            !isFinite(up))
        {
            throw std::invalid_argument(
                "Camera vectors must be finite."
            );
        }

        const Vector3 displacement =
            subtract(target, eye);

        if (!isFinite(displacement))
        {
            throw std::overflow_error(
                "Camera displacement exceeds the numeric range."
            );
        }

        const auto forward = normalize(displacement);
        const auto referenceUp = normalize(up);

        if (!forward || !referenceUp)
        {
            throw std::invalid_argument(
                "Camera direction and up vector must be nonzero."
            );
        }

        // Normalize up before the cross product to make
        // the angular degeneracy criterion dimensionless.
        const Vector3 sideVector =
            cross(*forward, *referenceUp);

        if (norm(sideVector) <= MIN_VIEW_SINE)
        {
            throw std::invalid_argument(
                "Camera direction and up vector are nearly parallel."
            );
        }

        const Vector3 side = *normalize(sideVector);

        const Vector3 correctedUp =
            cross(side, *forward);

        Matrix4 result = identity();

        // The camera basis vectors form the rows
        // of the world-to-camera transformation.
        result(0, 0) = side.x;
        result(0, 1) = side.y;
        result(0, 2) = side.z;

        result(1, 0) = correctedUp.x;
        result(1, 1) = correctedUp.y;
        result(1, 2) = correctedUp.z;

        result(2, 0) = -forward->x;
        result(2, 1) = -forward->y;
        result(2, 2) = -forward->z;

        result(0, 3) = checkedResult(
            -dot(side, eye)
        );

        result(1, 3) = checkedResult(
            -dot(correctedUp, eye)
        );

        result(2, 3) = checkedResult(
            dot(*forward, eye)
        );

        return result;
    }

    // =========================================================
    // PERSPECTIVE PROJECTION
    // =========================================================

    Matrix4 perspective(
        double fovYRadians,
        double aspectRatio,
        double nearPlane,
        double farPlane
    )
    {
        if (
            !std::isfinite(fovYRadians) ||
            !std::isfinite(aspectRatio) ||
            !std::isfinite(nearPlane) ||
            !std::isfinite(farPlane) ||
            fovYRadians <= 0.0 ||
            fovYRadians >= std::numbers::pi ||
            aspectRatio <= 0.0 ||
            nearPlane <= 0.0 ||
            farPlane <= nearPlane
        )
        {
            throw std::invalid_argument(
                "Invalid perspective projection parameters."
            );
        }

        const double focalScale = checkedResult(
            1.0 / std::tan(fovYRadians / 2.0)
        );

        const double horizontalScale = checkedResult(
            focalScale / aspectRatio
        );

        if (focalScale <= 0.0 ||
            horizontalScale <= 0.0)
        {
            throw std::overflow_error(
                "Projection scale is not representable."
            );
        }

        const double depthRange =
            farPlane - nearPlane;

        const double nearRatio =
            nearPlane / depthRange;

        const double farRatio =
            farPlane / depthRange;

        Matrix4 result;

        result(0, 0) = horizontalScale;
        result(1, 1) = focalScale;

        // Avoid directly calculating far + near
        // or far * near, which may overflow prematurely.
        result(2, 2) = checkedResult(
            -(farRatio + nearRatio)
        );

        result(2, 3) = checkedResult(
            -nearPlane * (2.0 * farRatio)
        );

        result(3, 2) = -1.0;

        return result;
    }
}