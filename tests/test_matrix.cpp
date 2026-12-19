#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <numbers>
#include <stdexcept>

#include "math/Matrix.hpp"

using slicer::math::Vector3;
using slicer::math::Vector4;
using slicer::math::Matrix4;

using slicer::math::identity;
using slicer::math::multiply;
using slicer::math::transform;
using slicer::math::transpose;
using slicer::math::inverse;
using slicer::math::transformPoint;
using slicer::math::transformDirection;
using slicer::math::translation;
using slicer::math::scaling;
using slicer::math::rotationX;
using slicer::math::rotationY;
using slicer::math::rotationZ;
using slicer::math::lookAt;
using slicer::math::perspective;
using slicer::math::norm;

// Absolute tolerance for the current small-scale tests.
// This is not a universal geometric tolerance.
constexpr double TEST_EPSILON = 1e-9;

constexpr double PI = std::numbers::pi;

bool matchesScalar(
    double result,
    double expected,
    double tolerance = TEST_EPSILON
)
{
    return std::isfinite(result) &&
           std::abs(result - expected) <= tolerance;
}

bool matchesVector3(
    const Vector3& result,
    const Vector3& expected
)
{
    return
        matchesScalar(result.x, expected.x) &&
        matchesScalar(result.y, expected.y) &&
        matchesScalar(result.z, expected.z);
}

bool matchesVector4(
    const Vector4& result,
    const Vector4& expected
)
{
    return
        matchesScalar(result.x, expected.x) &&
        matchesScalar(result.y, expected.y) &&
        matchesScalar(result.z, expected.z) &&
        matchesScalar(result.w, expected.w);
}

bool matchesMatrix(
    const Matrix4& result,
    const Matrix4& expected
)
{
    for (std::size_t row = 0; row < 4; ++row)
    {
        for (std::size_t column = 0; column < 4; ++column)
        {
            if (!matchesScalar(
                result(row, column),
                expected(row, column)
            ))
            {
                return false;
            }
        }
    }

    return true;
}

template<typename Exception, typename Callable>
bool throwsAs(Callable operation)
{
    try
    {
        operation();
    }
    catch (const Exception&)
    {
        return true;
    }
    catch (...)
    {
        return false;
    }

    return false;
}

/**
 * @brief Validates homogeneous matrix transformations.
 *
 * Covers storage, matrix algebra, affine transformations,
 * camera coordinates, perspective projection and invalid inputs.
 */
int main()
{
    int total = 0;
    int failures = 0;

    const auto record = [&](const char* name, bool passed)
    {
        ++total;
        failures += !passed;

        auto& output = passed ? std::cout : std::cerr;

        output << (passed ? "[PASS] " : "[FAIL] ")
               << name << '\n';
    };

    // =========================================================
    // MATRIX REPRESENTATION AND STORAGE
    // =========================================================

    const Matrix4 zero;

    bool allZero = true;

    for (const double value : zero.elements())
    {
        allZero = allZero && value == 0.0;
    }

    record(
        "Default matrix contains zero elements",
        allZero
    );

    const Matrix4 unit = identity();

    bool validIdentity = true;

    for (std::size_t row = 0; row < 4; ++row)
    {
        for (std::size_t column = 0; column < 4; ++column)
        {
            const double expected =
                row == column ? 1.0 : 0.0;

            validIdentity =
                validIdentity &&
                unit(row, column) == expected;
        }
    }

    record(
        "Identity matrix elements",
        validIdentity
    );

    Matrix4 storage;

    storage(1, 2) = 7.0;

    record(
        "Column-major matrix storage",
        storage(1, 2) == 7.0 &&
        storage.elements()[9] == 7.0 &&
        storage.elements()[6] == 0.0
    );

    record(
        "Reject invalid mutable row index",
        throwsAs<std::out_of_range>([&]()
        {
            storage(4, 0) = 1.0;
        })
    );

    record(
        "Reject invalid constant column index",
        throwsAs<std::out_of_range>([&]()
        {
            unit(0, 4);
        })
    );

    // =========================================================
    // FUNDAMENTAL MATRIX ALGEBRA
    // =========================================================

    Matrix4 a = identity();

    a(0, 0) = 1.0;
    a(0, 1) = 2.0;
    a(1, 0) = 3.0;
    a(1, 1) = 4.0;

    Matrix4 b = identity();

    b(0, 0) = 5.0;
    b(0, 1) = 6.0;
    b(1, 0) = 7.0;
    b(1, 1) = 8.0;

    record(
        "Left matrix identity",
        matchesMatrix(multiply(unit, a), a)
    );

    record(
        "Right matrix identity",
        matchesMatrix(multiply(a, unit), a)
    );

    Matrix4 expectedProduct = identity();

    expectedProduct(0, 0) = 19.0;
    expectedProduct(0, 1) = 22.0;
    expectedProduct(1, 0) = 43.0;
    expectedProduct(1, 1) = 50.0;

    record(
        "Standard matrix multiplication",
        matchesMatrix(
            multiply(a, b),
            expectedProduct
        )
    );

    record(
        "Standard matrix-vector multiplication",
        matchesVector4(
            transform(a, {2, 3, 4, 1}),
            {8, 18, 4, 1}
        )
    );

    const Matrix4 c =
        translation({2, 3, 4});

    record(
        "Matrix multiplication associativity",
        matchesMatrix(
            multiply(multiply(a, b), c),
            multiply(a, multiply(b, c))
        )
    );

    // =========================================================
    // AFFINE TRANSFORMATIONS
    // =========================================================

    const Matrix4 t =
        translation({2, 3, 4});

    record(
        "Translation of homogeneous point",
        matchesVector4(
            transform(t, {1, 2, 3, 1}),
            {3, 5, 7, 1}
        )
    );

    record(
        "Translation preserves homogeneous direction",
        matchesVector4(
            transform(t, {1, 2, 3, 0}),
            {1, 2, 3, 0}
        )
    );

    record(
        "Signed and zero scaling factors",
        matchesVector4(
            transform(
                scaling({2, -3, 0}),
                {1, 2, 3, 1}
            ),
            {2, -6, 0, 1}
        )
    );

    record(
        "Scaling of homogeneous direction",
        matchesVector4(
            transform(
                scaling({2, 3, 4}),
                {1, 2, 3, 0}
            ),
            {2, 6, 12, 0}
        )
    );

    record(
        "Right-handed X rotation",
        matchesVector4(
            transform(
                rotationX(PI / 2.0),
                {0, 1, 0, 1}
            ),
            {0, 0, 1, 1}
        )
    );

    record(
        "Right-handed Y rotation",
        matchesVector4(
            transform(
                rotationY(PI / 2.0),
                {0, 0, 1, 1}
            ),
            {1, 0, 0, 1}
        )
    );

    record(
        "Right-handed Z rotation",
        matchesVector4(
            transform(
                rotationZ(PI / 2.0),
                {1, 0, 0, 1}
            ),
            {0, 1, 0, 1}
        )
    );

    record(
        "Negative rotation angle",
        matchesVector4(
            transform(
                rotationZ(-PI / 2.0),
                {1, 0, 0, 1}
            ),
            {0, -1, 0, 1}
        )
    );

    record(
        "Inverse rotation composition",
        matchesMatrix(
            multiply(
                rotationZ(0.7),
                rotationZ(-0.7)
            ),
            unit
        )
    );

    const Vector4 rotated =
        transform(rotationY(0.7), {3, 4, 12, 0});

    record(
        "Rotation preserves vector magnitude",
        matchesScalar(
            norm({rotated.x, rotated.y, rotated.z}),
            13.0
        ) &&
        rotated.w == 0.0
    );

    const Matrix4 s =
        scaling({2, 3, 4});

    const Matrix4 r =
        rotationZ(PI / 2.0);

    const Matrix4 model =
        multiply(t, multiply(r, s));

    record(
        "Scale-rotation-translation composition",
        matchesVector4(
            transform(model, {1, 0, 0, 1}),
            {2, 5, 4, 1}
        )
    );

    record(
        "Translation and rotation do not commute",
        matchesVector4(
            transform(
                multiply(t, r),
                {1, 0, 0, 1}
            ),
            {2, 4, 4, 1}
        ) &&
        matchesVector4(
            transform(
                multiply(r, t),
                {1, 0, 0, 1}
            ),
            {-3, 3, 4, 1}
        )
    );

    // =========================================================
    // CAMERA VIEW TRANSFORMATION
    // =========================================================

    record(
        "Canonical camera view equals identity",
        matchesMatrix(
            lookAt(
                {0, 0, 0},
                {0, 0, -1},
                {0, 1, 0}
            ),
            unit
        )
    );

    // An oblique camera using the global Z-up convention.
    const Matrix4 view = lookAt(
        {3, 4, 0},
        {0, 0, 0},
        {0, 0, 1}
    );

    record(
        "Camera position maps to camera origin",
        matchesVector4(
            transform(view, {3, 4, 0, 1}),
            {0, 0, 0, 1}
        )
    );

    record(
        "Camera target maps to negative view Z",
        matchesVector4(
            transform(view, {0, 0, 0, 1}),
            {0, 0, -5, 1}
        )
    );

    record(
        "Camera right and up basis directions",
        matchesVector4(
            transform(view, {-0.8, 0.6, 0, 0}),
            {1, 0, 0, 0}
        ) &&
        matchesVector4(
            transform(view, {0, 0, 1, 0}),
            {0, 1, 0, 0}
        )
    );

    record(
        "Reject coincident camera position and target",
        throwsAs<std::invalid_argument>([]()
        {
            lookAt(
                {1, 2, 3},
                {1, 2, 3},
                {0, 0, 1}
            );
        })
    );

    record(
        "Reject zero camera up vector",
        throwsAs<std::invalid_argument>([]()
        {
            lookAt(
                {0, 0, 0},
                {0, 0, -1},
                {0, 0, 0}
            );
        })
    );

    record(
        "Reject parallel camera up vector",
        throwsAs<std::invalid_argument>([]()
        {
            lookAt(
                {0, 0, 0},
                {0, 0, -1},
                {0, 0, -2}
            );
        })
    );

    record(
        "Reject nearly parallel camera up vector",
        throwsAs<std::invalid_argument>([]()
        {
            lookAt(
                {0, 0, 0},
                {0, 0, -1},
                {1e-14, 0, -1}
            );
        })
    );

    const double nan =
        std::numeric_limits<double>::quiet_NaN();

    const double infinity =
        std::numeric_limits<double>::infinity();

    const double largest =
        std::numeric_limits<double>::max();

    record(
        "Reject non-finite camera coordinates",
        throwsAs<std::invalid_argument>([&]()
        {
            lookAt(
                {nan, 0, 0},
                {0, 0, 0},
                {0, 0, 1}
            );
        })
    );

    record(
        "Reject overflowing camera displacement",
        throwsAs<std::overflow_error>([&]()
        {
            lookAt(
                {-largest, 0, 0},
                {largest, 0, 0},
                {0, 0, 1}
            );
        })
    );

    // =========================================================
    // PERSPECTIVE PROJECTION
    // =========================================================

    const Matrix4 projection = perspective(
        PI / 2.0,
        2.0,
        1.0,
        10.0
    );

    record(
        "Near plane maps to NDC depth minus one",
        matchesVector4(
            transform(projection, {0, 0, -1, 1}),
            {0, 0, -1, 1}
        )
    );

    record(
        "Far plane maps to NDC depth plus one",
        matchesVector4(
            transform(projection, {0, 0, -10, 1}),
            {0, 0, 10, 10}
        )
    );

    record(
        "Horizontal frustum boundary",
        matchesVector4(
            transform(projection, {2, 0, -1, 1}),
            {1, 0, -1, 1}
        )
    );

    record(
        "Vertical frustum boundary",
        matchesVector4(
            transform(projection, {0, 1, -1, 1}),
            {0, 1, -1, 1}
        )
    );

    record(
        "Point behind camera has negative clip w",
        transform(
            projection,
            {0, 0, 2, 1}
        ).w == -2.0
    );

    record(
        "Reject zero field of view",
        throwsAs<std::invalid_argument>([]()
        {
            perspective(0.0, 1.0, 1.0, 10.0);
        })
    );

    record(
        "Reject field of view equal to pi",
        throwsAs<std::invalid_argument>([]()
        {
            perspective(PI, 1.0, 1.0, 10.0);
        })
    );

    record(
        "Reject zero aspect ratio",
        throwsAs<std::invalid_argument>([]()
        {
            perspective(PI / 2.0, 0.0, 1.0, 10.0);
        })
    );

    record(
        "Reject zero near clipping distance",
        throwsAs<std::invalid_argument>([]()
        {
            perspective(PI / 2.0, 1.0, 0.0, 10.0);
        })
    );

    record(
        "Reject coincident near and far planes",
        throwsAs<std::invalid_argument>([]()
        {
            perspective(PI / 2.0, 1.0, 5.0, 5.0);
        })
    );

    record(
        "Reject non-finite projection parameter",
        throwsAs<std::invalid_argument>([&]()
        {
            perspective(PI / 2.0, 1.0, 1.0, infinity);
        })
    );

    // =========================================================
    // NUMERICAL VALIDATION AND INTEGRATION
    // =========================================================

    record(
        "Reject non-finite translation offset",
        throwsAs<std::invalid_argument>([&]()
        {
            translation({nan, 0, 0});
        })
    );

    record(
        "Reject non-finite scaling factor",
        throwsAs<std::invalid_argument>([&]()
        {
            scaling({1, infinity, 1});
        })
    );

    record(
        "Reject non-finite rotation angles",
        throwsAs<std::invalid_argument>([&]()
        {
            rotationX(nan);
        }) &&
        throwsAs<std::invalid_argument>([&]()
        {
            rotationY(infinity);
        }) &&
        throwsAs<std::invalid_argument>([&]()
        {
            rotationZ(-infinity);
        })
    );

    const Matrix4 extremeScale =
        scaling({largest, 1, 1});

    record(
        "Reject overflowing matrix multiplication",
        throwsAs<std::overflow_error>([&]()
        {
            multiply(
                extremeScale,
                scaling({2, 1, 1})
            );
        })
    );

    record(
        "Reject overflowing vector transformation",
        throwsAs<std::overflow_error>([&]()
        {
            transform(
                extremeScale,
                {2, 0, 0, 1}
            );
        })
    );

    record(
        "Reject overflowing projection scale",
        throwsAs<std::overflow_error>([]()
        {
            perspective(
                PI / 2.0,
                std::numeric_limits<double>::denorm_min(),
                1.0,
                10.0
            );
        })
    );

    const Matrix4 sceneModel =
        translation({1, 0, 0});

    const Matrix4 sceneView = lookAt(
        {0, -5, 0},
        {0, 0, 0},
        {0, 0, 1}
    );

    const Matrix4 sceneProjection =
        perspective(
            PI / 2.0,
            1.0,
            1.0,
            10.0
        );

    const Matrix4 mvp = multiply(
        sceneProjection,
        multiply(sceneView, sceneModel)
    );

    const Vector4 clip =
        transform(mvp, {0, 0, 0, 1});

    record(
        "Complete model-view-projection transformation",
        matchesVector4(
            clip,
            {1, 0, 35.0 / 9.0, 5}
        ) &&
        matchesScalar(clip.x / clip.w, 0.2) &&
        matchesScalar(clip.y / clip.w, 0.0) &&
        matchesScalar(clip.z / clip.w, 7.0 / 9.0)
    );

    // =========================================================
    // MATRIX TRANSPOSITION
    // =========================================================

    Matrix4 expectedTranspose = identity();

    expectedTranspose(0, 0) = 1.0;
    expectedTranspose(0, 1) = 3.0;
    expectedTranspose(1, 0) = 2.0;
    expectedTranspose(1, 1) = 4.0;

    record(
        "Transpose of a nonsymmetric matrix",
        matchesMatrix(
            transpose(a),
            expectedTranspose
        )
    );

    record(
        "Double transpose preserves matrix",
        matchesMatrix(
            transpose(transpose(a)),
            a
        )
    );

    Matrix4 nonFiniteMatrix = identity();

    nonFiniteMatrix(0, 0) = nan;

    record(
        "Reject non-finite matrix transpose",
        throwsAs<std::invalid_argument>([&]()
        {
            transpose(nonFiniteMatrix);
        })
    );

    // =========================================================
    // MATRIX INVERSION
    // =========================================================

    record(
        "Inverse of identity matrix",
        matchesMatrix(
            inverse(unit),
            unit
        )
    );

    record(
        "Inverse of translation matrix",
        matchesMatrix(
            inverse(t),
            translation({-2, -3, -4})
        )
    );

    record(
        "Inverse of rotation equals transpose",
        matchesMatrix(
            inverse(rotationY(0.7)),
            transpose(rotationY(0.7))
        )
    );

    record(
        "Inverse of signed nonuniform scaling",
        matchesMatrix(
            inverse(scaling({2, -4, 8})),
            scaling({0.5, -0.25, 0.125})
        )
    );

    Matrix4 permutation = identity();

    permutation(0, 0) = 0.0;
    permutation(1, 1) = 0.0;
    permutation(0, 1) = 1.0;
    permutation(1, 0) = 1.0;

    record(
        "Matrix inversion requires row pivoting",
        matchesMatrix(
            inverse(permutation),
            permutation
        )
    );

    const Matrix4 inverseModel =
        inverse(model);

    record(
        "Affine inverse satisfies both multiplication orders",
        matchesMatrix(
            multiply(model, inverseModel),
            unit
        ) &&
        matchesMatrix(
            multiply(inverseModel, model),
            unit
        )
    );

    const Matrix4 inverseProjection =
        inverse(projection);

    record(
        "Perspective projection has a valid inverse",
        matchesMatrix(
            multiply(projection, inverseProjection),
            unit
        ) &&
        matchesMatrix(
            multiply(inverseProjection, projection),
            unit
        )
    );

    const Matrix4 viewProjection =
        multiply(sceneProjection, sceneView);

    const Vector3 worldPoint{1, 0, 0};

    const Vector3 projectedPoint =
        transformPoint(viewProjection, worldPoint);

    record(
        "World projection and inverse projection round trip",
        matchesVector3(
            transformPoint(
                inverse(viewProjection),
                projectedPoint
            ),
            worldPoint
        )
    );

    record(
        "Reject inverse of zero matrix",
        throwsAs<std::domain_error>([&]()
        {
            inverse(zero);
        })
    );

    Matrix4 dependentRows = identity();

    for (std::size_t k = 0; k < 4; ++k)
    {
        dependentRows(1, k) =
            dependentRows(0, k);
    }

    record(
        "Reject matrix with duplicate rows",
        throwsAs<std::domain_error>([&]()
        {
            inverse(dependentRows);
        })
    );

    record(
        "Reject singular zero scaling",
        throwsAs<std::domain_error>([]()
        {
            inverse(scaling({1, 0, 1}));
        })
    );

    record(
        "Reject non-finite matrix inversion",
        throwsAs<std::invalid_argument>([&]()
        {
            inverse(nonFiniteMatrix);
        })
    );

    const Matrix4 mixedScale =
        scaling({1e-200, 1e200, 2.0});

    const Matrix4 inverseMixedScale =
        inverse(mixedScale);

    record(
        "Invert extremely small and large scaling factors",
        matchesMatrix(
            multiply(mixedScale, inverseMixedScale),
            unit
        ) &&
        matchesMatrix(
            multiply(inverseMixedScale, mixedScale),
            unit
        )
    );

    const Matrix4 largeTranslation =
        translation({1e200, -1e200, 1e200});

    record(
        "Invert large translation without absolute pivot threshold",
        matchesMatrix(
            multiply(
                largeTranslation,
                inverse(largeTranslation)
            ),
            unit
        )
    );

    Matrix4 nearlyDependent = identity();

    nearlyDependent(0, 0) = 1.0;
    nearlyDependent(0, 1) = 1.0;
    nearlyDependent(1, 0) = 1.0;
    nearlyDependent(1, 1) = 1.0 + 1e-8;

    const Matrix4 inverseNearlyDependent =
        inverse(nearlyDependent);

    record(
        "Invert nearly dependent nonsingular matrix",
        matchesScalar(
            multiply(
                nearlyDependent,
                inverseNearlyDependent
            )(0, 0),
            1.0,
            1e-6
        ) &&
        matchesScalar(
            multiply(
                inverseNearlyDependent,
                nearlyDependent
            )(1, 1),
            1.0,
            1e-6
        )
    );

    record(
        "Reject inverse exceeding double precision range",
        throwsAs<std::overflow_error>([]()
        {
            inverse(
                scaling({
                    std::numeric_limits<double>::denorm_min(),
                    1.0,
                    1.0
                })
            );
        })
    );

    // =========================================================
    // CARTESIAN POINT TRANSFORMATION
    // =========================================================

    record(
        "Identity preserves Cartesian point",
        matchesVector3(
            transformPoint(unit, {1, 2, 3}),
            {1, 2, 3}
        )
    );

    record(
        "Translate Cartesian point",
        matchesVector3(
            transformPoint(t, {1, 2, 3}),
            {3, 5, 7}
        )
    );

    record(
        "Transform point with composed affine matrix",
        matchesVector3(
            transformPoint(model, {1, 0, 0}),
            {2, 5, 4}
        )
    );

    record(
        "Perspective division produces NDC coordinates",
        matchesVector3(
            transformPoint(
                projection,
                {2, 0, -2}
            ),
            {0.5, 0.0, 1.0 / 9.0}
        )
    );

    Matrix4 negativeW = identity();

    negativeW(3, 3) = -2.0;

    record(
        "Allow negative nonzero homogeneous w",
        matchesVector3(
            transformPoint(
                negativeW,
                {2, 4, 6}
            ),
            {-1, -2, -3}
        )
    );

    record(
        "Reject zero homogeneous w",
        throwsAs<std::domain_error>([&]()
        {
            transformPoint(
                projection,
                {1, 2, 0}
            );
        })
    );

    Matrix4 smallW = identity();

    smallW(3, 3) = 1e-200;

    record(
        "Allow small representable homogeneous w",
        matchesVector3(
            transformPoint(
                smallW,
                {2e-200, -3e-200, 4e-200}
            ),
            {2, -3, 4}
        )
    );

    record(
        "Reject non-finite Cartesian point",
        throwsAs<std::invalid_argument>([&]()
        {
            transformPoint(unit, {nan, 0, 0});
        })
    );

    record(
        "Reject non-finite point transformation matrix",
        throwsAs<std::invalid_argument>([&]()
        {
            transformPoint(
                nonFiniteMatrix,
                {1, 2, 3}
            );
        })
    );

    Matrix4 overflowingDivision = identity();

    overflowingDivision(3, 3) =
        std::numeric_limits<double>::denorm_min();

    record(
        "Reject overflowing homogeneous division",
        throwsAs<std::overflow_error>([&]()
        {
            transformPoint(
                overflowingDivision,
                {1, 0, 0}
            );
        })
    );

    // =========================================================
    // DIRECTION TRANSFORMATION
    // =========================================================

    record(
        "Translation preserves Cartesian direction",
        matchesVector3(
            transformDirection(t, {1, 2, 3}),
            {1, 2, 3}
        )
    );

    record(
        "Direction transformation preserves scaling",
        matchesVector3(
            transformDirection(
                model,
                {1, 0, 0}
            ),
            {0, 2, 0}
        )
    );

    record(
        "Allow zero direction",
        matchesVector3(
            transformDirection(model, {0, 0, 0}),
            {0, 0, 0}
        )
    );

    record(
        "Reject projective direction transformation",
        throwsAs<std::invalid_argument>([&]()
        {
            transformDirection(
                projection,
                {1, 0, 0}
            );
        })
    );

    record(
        "Reject non-finite direction",
        throwsAs<std::invalid_argument>([&]()
        {
            transformDirection(
                unit,
                {0, infinity, 0}
            );
        })
    );

    record(
        "Reject non-finite direction transformation matrix",
        throwsAs<std::invalid_argument>([&]()
        {
            transformDirection(
                nonFiniteMatrix,
                {1, 0, 0}
            );
        })
    );

    record(
        "Reject overflowing direction transformation",
        throwsAs<std::overflow_error>([&]()
        {
            transformDirection(
                extremeScale,
                {2, 0, 0}
            );
        })
    );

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