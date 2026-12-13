#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string_view>

#include "camera/OrbitCamera.hpp"
#include "geometry/MeshGeometry.hpp"
#include "math/Matrix.hpp"
#include "math/Vector.hpp"

using slicer::camera::OrbitCamera;
using slicer::geometry::AABB;

using slicer::math::Vector3;
using slicer::math::Vector4;
using slicer::math::Matrix4;

using slicer::math::dot;
using slicer::math::cross;
using slicer::math::norm;
using slicer::math::subtract;
using slicer::math::multiply;
using slicer::math::transform;
using slicer::math::lookAt;

namespace
{
    constexpr double PI = std::numbers::pi;

    constexpr double EPSILON = 1e-9;

    constexpr double MAX_ELEVATION =
        89.0 * PI / 180.0;

    const double REFERENCE_RADIUS =
        std::sqrt(300.0);

    const double NAN_VALUE =
        std::numeric_limits<double>::quiet_NaN();

    const double INFINITY_VALUE =
        std::numeric_limits<double>::infinity();

    const double MAX_DOUBLE =
        std::numeric_limits<double>::max();

    constexpr AABB CUBE_BOUNDS{
        {-10.0, -10.0, -10.0},
        {10.0, 10.0, 10.0}
    };

    // =========================================================
    // TEST EXECUTION
    // =========================================================

    class TestRunner
    {
    public:
        template<typename Operation>
        void run(
            std::string_view name,
            Operation&& operation
        )
        {
            ++m_total;

            bool passed = false;

            try
            {
                passed = operation();
            }
            catch (const std::exception& error)
            {
                std::cerr
                    << "Unexpected exception: "
                    << error.what() << '\n';
            }
            catch (...)
            {
                std::cerr
                    << "Unexpected unknown exception.\n";
            }

            if (!passed)
            {
                ++m_failures;
            }

            auto& output =
                passed ? std::cout : std::cerr;

            output
                << (passed ? "[PASS] " : "[FAIL] ")
                << name << '\n';
        }

        int finish() const
        {
            std::cout
                << "\nTotal tests: "
                << m_total << '\n'
                << "Passed: "
                << m_total - m_failures << '\n'
                << "Failed: "
                << m_failures << '\n';

            return m_failures == 0
                ? EXIT_SUCCESS
                : EXIT_FAILURE;
        }

    private:
        std::size_t m_total = 0;
        std::size_t m_failures = 0;
    };

    // =========================================================
    // NUMERICAL COMPARISONS
    // =========================================================

    bool near(
        double actual,
        double expected,
        double tolerance = EPSILON
    )
    {
        return
            std::isfinite(actual) &&
            std::isfinite(expected) &&
            std::abs(actual - expected) <= tolerance;
    }

    bool near(
        const Vector3& actual,
        const Vector3& expected,
        double tolerance = EPSILON
    )
    {
        return
            near(actual.x, expected.x, tolerance) &&
            near(actual.y, expected.y, tolerance) &&
            near(actual.z, expected.z, tolerance);
    }

    bool near(
        const Vector4& actual,
        const Vector4& expected,
        double tolerance = EPSILON
    )
    {
        return
            near(actual.x, expected.x, tolerance) &&
            near(actual.y, expected.y, tolerance) &&
            near(actual.z, expected.z, tolerance) &&
            near(actual.w, expected.w, tolerance);
    }

    bool near(
        const Matrix4& actual,
        const Matrix4& expected
    )
    {
        for (std::size_t i = 0; i < 16; ++i)
        {
            if (!near(
                actual.elements()[i],
                expected.elements()[i]
            ))
            {
                return false;
            }
        }

        return true;
    }

    bool finiteMatrix(const Matrix4& matrix)
    {
        for (const double value : matrix.elements())
        {
            if (!std::isfinite(value))
            {
                return false;
            }
        }

        return true;
    }

    // =========================================================
    // REFERENCE CAMERA
    // =========================================================

    OrbitCamera makeAxisCamera()
    {
        OrbitCamera camera;

        // Azimuth and elevation equal to zero place
        // the camera on the positive world X axis.
        camera.orbit(
            -camera.azimuth(),
            -camera.elevation()
        );

        return camera;
    }

    double expectedPanScale(
        double distance,
        double viewportHeight
    )
    {
        // tan(pi / 8) = sqrt(2) - 1.
        // Use an independent analytical identity
        // instead of duplicating the production formula.
        return
            2.0 * distance *
            (std::sqrt(2.0) - 1.0) /
            viewportHeight;
    }

    bool validClipping(const OrbitCamera& camera)
    {
        const auto planes =
            camera.clippingPlanes();

        return
            std::isfinite(planes.nearPlane) &&
            std::isfinite(planes.farPlane) &&
            planes.nearPlane > 0.0 &&
            planes.farPlane > planes.nearPlane;
    }

    // =========================================================
    // EXACT STATE COMPARISON
    // =========================================================

    bool sameState(
        const OrbitCamera& first,
        const OrbitCamera& second
    )
    {
        const auto firstPlanes =
            first.clippingPlanes();

        const auto secondPlanes =
            second.clippingPlanes();

        // Failed operations must preserve the previous
        // numerical state exactly, not approximately.
        return
            near(first.target(), second.target(), 0.0) &&
            near(first.position(), second.position(), 0.0) &&
            first.distance() == second.distance() &&
            first.azimuth() == second.azimuth() &&
            first.elevation() == second.elevation() &&
            first.verticalFovRadians() ==
                second.verticalFovRadians() &&
            firstPlanes.nearPlane ==
                secondPlanes.nearPlane &&
            firstPlanes.farPlane ==
                secondPlanes.farPlane &&
            first.viewMatrix().elements() ==
                second.viewMatrix().elements() &&
            first.projectionMatrix(1.5).elements() ==
                second.projectionMatrix(1.5).elements();
    }

    template<typename ExpectedException, typename Operation>
    bool rejectsWithoutChange(
        OrbitCamera& camera,
        Operation&& operation
    )
    {
        const OrbitCamera previous = camera;

        try
        {
            operation();
        }
        catch (const ExpectedException&)
        {
            return sameState(camera, previous);
        }

        return false;
    }

    // =========================================================
    // FRUSTUM VALIDATION
    // =========================================================

    std::array<Vector3, 8> corners(
        const AABB& bounds
    )
    {
        const auto& a = bounds.minimum;
        const auto& b = bounds.maximum;

        return {
            Vector3{a.x, a.y, a.z},
            Vector3{b.x, a.y, a.z},
            Vector3{b.x, b.y, a.z},
            Vector3{a.x, b.y, a.z},
            Vector3{a.x, a.y, b.z},
            Vector3{b.x, a.y, b.z},
            Vector3{b.x, b.y, b.z},
            Vector3{a.x, b.y, b.z}
        };
    }

    bool fitsBounds(
        const OrbitCamera& camera,
        const AABB& bounds,
        double aspectRatio
    )
    {
        const Matrix4 vp = multiply(
            camera.projectionMatrix(aspectRatio),
            camera.viewMatrix()
        );

        for (const auto& point : corners(bounds))
        {
            const Vector4 clip = transform(
                vp,
                {point.x, point.y, point.z, 1.0}
            );

            // A point with non-positive clip W lies
            // on or behind the camera projection plane.
            if (
                !std::isfinite(clip.w) ||
                clip.w <= 0.0
            )
            {
                return false;
            }

            const Vector3 ndc{
                clip.x / clip.w,
                clip.y / clip.w,
                clip.z / clip.w
            };

            if (
                !std::isfinite(ndc.x) ||
                !std::isfinite(ndc.y) ||
                !std::isfinite(ndc.z) ||
                std::abs(ndc.x) > 1.0 + EPSILON ||
                std::abs(ndc.y) > 1.0 + EPSILON ||
                std::abs(ndc.z) > 1.0 + EPSILON
            )
            {
                return false;
            }
        }

        return true;
    }

    bool boundsWithinDepthRange(
        const OrbitCamera& camera,
        const AABB& bounds
    )
    {
        const auto view =
            camera.viewMatrix();

        const auto planes =
            camera.clippingPlanes();

        // Test depth independently of horizontal
        // and vertical screen visibility.
        for (const auto& point : corners(bounds))
        {
            const auto cameraPoint = transform(
                view,
                {point.x, point.y, point.z, 1.0}
            );

            const double depth = -cameraPoint.z;

            if (
                depth < planes.nearPlane - EPSILON ||
                depth > planes.farPlane + EPSILON
            )
            {
                return false;
            }
        }

        return true;
    }

    // =========================================================
    // VIEW MATRIX BASIS VALIDATION
    // =========================================================

    bool orthonormalView(
        const OrbitCamera& camera
    )
    {
        const auto view =
            camera.viewMatrix();

        const Vector3 right{
            view(0, 0), view(0, 1), view(0, 2)
        };

        const Vector3 up{
            view(1, 0), view(1, 1), view(1, 2)
        };

        const Vector3 backward{
            view(2, 0), view(2, 1), view(2, 2)
        };

        // A right-handed orthonormal frame has unit
        // axes, zero pairwise dot products and a
        // positive orientation determinant.
        return
            near(norm(right), 1.0) &&
            near(norm(up), 1.0) &&
            near(norm(backward), 1.0) &&
            near(dot(right, up), 0.0) &&
            near(dot(right, backward), 0.0) &&
            near(dot(up, backward), 0.0) &&
            near(cross(right, up), backward);
    }
}

/**
 * @brief Validates orbital camera mathematics and constraints.
 *
 * Tests camera state, projection, clipping, scene framing,
 * numerical boundary conditions and exception guarantees.
 *
 * Does not require Qt, OpenGL or a graphical context.
 */
int main()
{
    TestRunner tests;

    // =========================================================
    // INITIAL CAMERA STATE — 4 TESTS
    // =========================================================

    tests.run("Default camera target", []()
    {
        const OrbitCamera camera;

        return near(
            camera.target(),
            {0.0, 0.0, 0.0}
        );
    });

    tests.run("Default camera position and distance", []()
    {
        const OrbitCamera camera;

        return
            near(
                camera.position(),
                {45.0, -60.0, 40.0}
            ) &&
            near(camera.distance(), 85.0) &&
            near(norm(camera.position()), 85.0);
    });

    tests.run("Default camera angles and field of view", []()
    {
        const OrbitCamera camera;

        return
            near(
                camera.azimuth(),
                std::atan2(-60.0, 45.0)
            ) &&
            near(
                camera.elevation(),
                std::asin(40.0 / 85.0)
            ) &&
            near(camera.verticalFovRadians(), PI / 4.0);
    });

    tests.run("Default view preserves reference camera", []()
    {
        const OrbitCamera camera;

        const auto expected = lookAt(
            {45.0, -60.0, 40.0},
            {0.0, 0.0, 0.0},
            {0.0, 0.0, 1.0}
        );

        return near(camera.viewMatrix(), expected);
    });

    // =========================================================
    // ORBITAL ROTATION — 7 TESTS
    // =========================================================

    tests.run("Quarter-turn azimuth rotation", []()
    {
        auto camera = makeAxisCamera();

        camera.orbit(PI / 2.0, 0.0);

        return
            near(camera.position(), {0.0, 85.0, 0.0}) &&
            near(camera.target(), {0.0, 0.0, 0.0}) &&
            near(camera.distance(), 85.0);
    });

    tests.run("Positive elevation rotation", []()
    {
        auto camera = makeAxisCamera();

        camera.orbit(0.0, PI / 6.0);

        return near(
            camera.position(),
            {
                85.0 * std::sqrt(3.0) / 2.0,
                0.0,
                42.5
            }
        );
    });

    tests.run("Full-turn azimuth periodicity", []()
    {
        OrbitCamera camera;

        const auto previous = camera.position();

        camera.orbit(2.0 * PI, 0.0);

        return
            near(camera.position(), previous) &&
            near(camera.distance(), 85.0);
    });

    tests.run("Extreme finite azimuth remains wrapped", []()
    {
        OrbitCamera camera;

        camera.orbit(1e100, 0.0);

        return
            camera.azimuth() >= -PI &&
            camera.azimuth() <= PI &&
            near(norm(camera.position()), 85.0) &&
            finiteMatrix(camera.viewMatrix());
    });

    tests.run("Upper elevation constraint", []()
    {
        OrbitCamera camera;

        camera.orbit(0.0, 100.0);

        return
            near(camera.elevation(), MAX_ELEVATION) &&
            orthonormalView(camera);
    });

    tests.run("Lower elevation constraint", []()
    {
        OrbitCamera camera;

        camera.orbit(0.0, -100.0);

        return
            near(camera.elevation(), -MAX_ELEVATION) &&
            orthonormalView(camera);
    });

    tests.run("Zero orbital displacement preserves state", []()
    {
        OrbitCamera camera;

        const OrbitCamera previous = camera;

        camera.orbit(0.0, 0.0);

        return sameState(camera, previous);
    });

    // =========================================================
    // CAMERA PAN — 6 TESTS
    // =========================================================

    tests.run("Horizontal pan direction and magnitude", []()
    {
        auto camera = makeAxisCamera();

        const double displacement =
            100.0 * expectedPanScale(85.0, 600.0);

        camera.pan(100.0, 0.0, 600.0);

        return
            near(
                camera.target(),
                {0.0, -displacement, 0.0}
            ) &&
            near(
                camera.position(),
                {85.0, -displacement, 0.0}
            ) &&
            near(camera.distance(), 85.0);
    });

    tests.run("Vertical pan direction and magnitude", []()
    {
        auto camera = makeAxisCamera();

        const double displacement =
            100.0 * expectedPanScale(85.0, 600.0);

        camera.pan(0.0, 100.0, 600.0);

        return
            near(
                camera.target(),
                {0.0, 0.0, displacement}
            ) &&
            near(
                camera.position(),
                {85.0, 0.0, displacement}
            );
    });

    tests.run("Combined pan preserves orbital orientation", []()
    {
        auto camera = makeAxisCamera();

        const double scale =
            expectedPanScale(85.0, 600.0);

        camera.pan(40.0, -30.0, 600.0);

        return
            near(
                camera.target(),
                {0.0, -40.0 * scale, -30.0 * scale}
            ) &&
            near(camera.azimuth(), 0.0) &&
            near(camera.elevation(), 0.0) &&
            near(camera.distance(), 85.0) &&
            near(
                subtract(
                    camera.position(),
                    camera.target()
                ),
                {85.0, 0.0, 0.0}
            );
    });

    tests.run("Pan scale is proportional to orbital distance", []()
    {
        auto first = makeAxisCamera();
        auto second = makeAxisCamera();

        // A negative zoom input doubles the distance.
        second.zoom(-std::log(2.0) / 0.15);

        first.pan(100.0, 0.0, 600.0);
        second.pan(100.0, 0.0, 600.0);

        return
            near(second.distance(), 170.0) &&
            near(
                second.target().y,
                2.0 * first.target().y
            );
    });

    tests.run("Pan scale is inversely proportional to height", []()
    {
        auto first = makeAxisCamera();
        auto second = makeAxisCamera();

        first.pan(100.0, 0.0, 600.0);
        second.pan(100.0, 0.0, 1200.0);

        return near(
            second.target().y,
            0.5 * first.target().y
        );
    });

    tests.run("Zero pan displacement preserves state", []()
    {
        OrbitCamera camera;

        const OrbitCamera previous = camera;

        camera.pan(0.0, 0.0, 600.0);

        return sameState(camera, previous);
    });

    // =========================================================
    // EXPONENTIAL ZOOM — 7 TESTS
    // =========================================================

    tests.run("Positive zoom reduces orbital distance", []()
    {
        OrbitCamera camera;

        camera.zoom(1.0);

        return
            near(
                camera.distance(),
                85.0 * std::exp(-0.15)
            ) &&
            camera.distance() < 85.0 &&
            near(camera.target(), {0.0, 0.0, 0.0});
    });

    tests.run("Negative zoom increases orbital distance", []()
    {
        OrbitCamera camera;

        camera.zoom(-1.0);

        return
            near(
                camera.distance(),
                85.0 * std::exp(0.15)
            ) &&
            camera.distance() > 85.0;
    });

    tests.run("Inverse zoom restores distance and orientation", []()
    {
        OrbitCamera camera;

        const auto previousPosition =
            camera.position();

        const double azimuth =
            camera.azimuth();

        const double elevation =
            camera.elevation();

        camera.zoom(3.0);
        camera.zoom(-3.0);

        return
            near(camera.distance(), 85.0) &&
            near(camera.position(), previousPosition) &&
            camera.azimuth() == azimuth &&
            camera.elevation() == elevation;
    });

    tests.run("Fractional wheel steps compose correctly", []()
    {
        OrbitCamera first;
        OrbitCamera second;

        first.zoom(0.5);
        first.zoom(0.5);

        second.zoom(1.0);

        return near(
            first.distance(),
            second.distance()
        );
    });

    tests.run("Extreme positive zoom saturates safely", []()
    {
        OrbitCamera camera;

        camera.zoom(MAX_DOUBLE);

        return
            near(
                camera.distance(),
                0.02 * REFERENCE_RADIUS
            ) &&
            validClipping(camera) &&
            finiteMatrix(camera.projectionMatrix(1.0));
    });

    tests.run("Extreme negative zoom saturates safely", []()
    {
        OrbitCamera camera;

        camera.zoom(-MAX_DOUBLE);

        return
            near(
                camera.distance(),
                10000.0 * REFERENCE_RADIUS
            ) &&
            validClipping(camera) &&
            finiteMatrix(camera.projectionMatrix(1.0));
    });

    tests.run("Zero zoom preserves state", []()
    {
        OrbitCamera camera;

        const OrbitCamera previous = camera;

        camera.zoom(0.0);

        return sameState(camera, previous);
    });

    // =========================================================
    // AUTOMATIC FRAMING — 9 TESTS
    // =========================================================

    tests.run("Fit reference cube in landscape viewport", []()
    {
        OrbitCamera camera;

        camera.fitToBounds(
            CUBE_BOUNDS,
            16.0 / 9.0
        );

        const double expected =
            1.10 * REFERENCE_RADIUS /
            std::sin(PI / 8.0);

        return
            near(camera.distance(), expected) &&
            near(camera.target(), {0.0, 0.0, 0.0}) &&
            fitsBounds(
                camera,
                CUBE_BOUNDS,
                16.0 / 9.0
            );
    });

    tests.run("Fit reference cube in portrait viewport", []()
    {
        OrbitCamera camera;

        camera.fitToBounds(
            CUBE_BOUNDS,
            9.0 / 16.0
        );

        return
            camera.distance() >
                1.10 * REFERENCE_RADIUS /
                std::sin(PI / 8.0) &&
            fitsBounds(
                camera,
                CUBE_BOUNDS,
                9.0 / 16.0
            );
    });

    tests.run("Fit translated geometry", []()
    {
        OrbitCamera camera;

        const AABB bounds{
            {90.0, 190.0, 290.0},
            {110.0, 210.0, 310.0}
        };

        camera.fitToBounds(bounds, 1.5);

        return
            near(
                camera.target(),
                {100.0, 200.0, 300.0}
            ) &&
            fitsBounds(camera, bounds, 1.5);
    });

    tests.run("Fit restores framing without resetting angles", []()
    {
        OrbitCamera camera;

        camera.orbit(0.7, -0.3);
        camera.pan(200.0, 100.0, 600.0);
        camera.zoom(-5.0);

        const double azimuth =
            camera.azimuth();

        const double elevation =
            camera.elevation();

        camera.fitToBounds(CUBE_BOUNDS, 1.0);

        return
            camera.azimuth() == azimuth &&
            camera.elevation() == elevation &&
            near(camera.target(), {0.0, 0.0, 0.0}) &&
            fitsBounds(camera, CUBE_BOUNDS, 1.0);
    });

    tests.run("Fit point-sized bounds", []()
    {
        OrbitCamera camera;

        const AABB bounds{
            {2.0, -3.0, 5.0},
            {2.0, -3.0, 5.0}
        };

        camera.fitToBounds(bounds, 1.0);

        return
            near(camera.target(), {2.0, -3.0, 5.0}) &&
            near(
                camera.distance(),
                1.10 / std::sin(PI / 8.0)
            ) &&
            fitsBounds(camera, bounds, 1.0);
    });

    tests.run("Fit tiny geometry uses minimum reference radius", []()
    {
        OrbitCamera camera;

        const AABB bounds{
            {0.0, 0.0, 0.0},
            {1e-10, 1e-10, 1e-10}
        };

        camera.fitToBounds(bounds, 1.0);

        return
            near(
                camera.distance(),
                1.10e-6 / std::sin(PI / 8.0),
                1e-15
            ) &&
            fitsBounds(camera, bounds, 1.0);
    });

    tests.run("Fit elongated geometry at different orientations", []()
    {
        OrbitCamera camera;

        const AABB bounds{
            {-100.0, -5.0, -2.0},
            {100.0, 5.0, 2.0}
        };

        camera.fitToBounds(bounds, 0.75);

        if (!fitsBounds(camera, bounds, 0.75))
        {
            return false;
        }

        // A conservative bounding sphere must remain
        // framed after orbital rotation around its center.
        camera.orbit(PI / 2.0, 0.3);

        return fitsBounds(camera, bounds, 0.75);
    });

    tests.run("Fit planar geometry", []()
    {
        OrbitCamera camera;

        const AABB bounds{
            {-20.0, -10.0, 0.0},
            {20.0, 10.0, 0.0}
        };

        camera.fitToBounds(bounds, 1.0);

        return
            validClipping(camera) &&
            fitsBounds(camera, bounds, 1.0);
    });

    tests.run("Fit large finite geometry in double precision", []()
    {
        OrbitCamera camera;

        const AABB bounds{
            {-1e100, -1e100, -1e100},
            {1e100, 1e100, 1e100}
        };

        camera.fitToBounds(bounds, 1.0);

        // This is a CPU-side mathematical test.
        // GPU float representability is not required.
        return
            finiteMatrix(camera.viewMatrix()) &&
            finiteMatrix(camera.projectionMatrix(1.0)) &&
            fitsBounds(camera, bounds, 1.0);
    });

    // =========================================================
    // ADAPTIVE CLIPPING — 5 TESTS
    // =========================================================

    tests.run("Default clipping planes", []()
    {
        const OrbitCamera camera;

        const auto planes =
            camera.clippingPlanes();

        return
            near(planes.nearPlane, 42.5) &&
            near(
                planes.farPlane,
                85.0 + 1.10 * REFERENCE_RADIUS
            ) &&
            boundsWithinDepthRange(
                camera,
                CUBE_BOUNDS
            );
    });

    tests.run("Clipping planes after automatic framing", []()
    {
        OrbitCamera camera;

        camera.fitToBounds(CUBE_BOUNDS, 1.0);

        return
            validClipping(camera) &&
            boundsWithinDepthRange(
                camera,
                CUBE_BOUNDS
            );
    });

    tests.run("Positive clipping floor inside reference sphere", []()
    {
        OrbitCamera camera;

        camera.zoom(MAX_DOUBLE);

        const auto planes =
            camera.clippingPlanes();

        return
            validClipping(camera) &&
            near(
                planes.nearPlane,
                1e-4 * REFERENCE_RADIUS
            ) &&
            near(
                planes.farPlane,
                1.12 * REFERENCE_RADIUS
            );
    });

    tests.run("Far clipping follows extreme zoom out", []()
    {
        OrbitCamera camera;

        camera.zoom(-MAX_DOUBLE);

        const auto planes =
            camera.clippingPlanes();

        return
            validClipping(camera) &&
            planes.farPlane > 500.0 &&
            near(
                planes.farPlane,
                camera.distance() +
                    1.10 * REFERENCE_RADIUS,
                1e-8
            ) &&
            boundsWithinDepthRange(
                camera,
                CUBE_BOUNDS
            );
    });

    tests.run("Clipping follows scene depth after pan and orbit", []()
    {
        auto camera = makeAxisCamera();

        camera.pan(600.0, 0.0, 600.0);
        camera.orbit(-PI / 2.0, 0.0);

        // After the pan and quarter-turn, the scene
        // center is farther away than the orbital target.
        const double expectedDepth =
            85.0 +
            600.0 * expectedPanScale(85.0, 600.0);

        const auto planes =
            camera.clippingPlanes();

        return
            near(
                planes.farPlane,
                expectedDepth + 1.10 * REFERENCE_RADIUS
            ) &&
            boundsWithinDepthRange(
                camera,
                CUBE_BOUNDS
            );
    });

    // =========================================================
    // MATRIX INTEGRATION — 4 TESTS
    // =========================================================

    tests.run("View maps eye to origin and target to negative Z", []()
    {
        OrbitCamera camera;

        camera.orbit(0.5, -0.2);
        camera.pan(80.0, 30.0, 600.0);
        camera.zoom(2.0);

        const auto view = camera.viewMatrix();
        const auto eye = camera.position();
        const auto target = camera.target();

        return
            near(
                transform(
                    view,
                    {eye.x, eye.y, eye.z, 1.0}
                ),
                {0.0, 0.0, 0.0, 1.0}
            ) &&
            near(
                transform(
                    view,
                    {target.x, target.y, target.z, 1.0}
                ),
                {0.0, 0.0, -camera.distance(), 1.0}
            );
    });

    tests.run("View basis is right-handed and orthonormal", []()
    {
        OrbitCamera camera;

        camera.orbit(2.0, 0.7);
        camera.pan(-100.0, 250.0, 720.0);

        return orthonormalView(camera);
    });

    tests.run("Projection maps near and far planes to NDC", []()
    {
        const OrbitCamera camera;

        const auto planes =
            camera.clippingPlanes();

        const auto projection =
            camera.projectionMatrix(1.0);

        const auto nearPoint = transform(
            projection,
            {0.0, 0.0, -planes.nearPlane, 1.0}
        );

        const auto farPoint = transform(
            projection,
            {0.0, 0.0, -planes.farPlane, 1.0}
        );

        return
            nearPoint.w > 0.0 &&
            farPoint.w > 0.0 &&
            near(nearPoint.z / nearPoint.w, -1.0) &&
            near(farPoint.z / farPoint.w, 1.0);
    });

    tests.run("Projection respects viewport aspect ratio", []()
    {
        const OrbitCamera camera;

        const auto square =
            camera.projectionMatrix(1.0);

        const auto wide =
            camera.projectionMatrix(2.0);

        // Vertical focal length is sqrt(2) + 1
        // for a vertical field of view of 45 degrees.
        const double expected =
            std::sqrt(2.0) + 1.0;

        return
            near(square(0, 0), expected) &&
            near(square(1, 1), expected) &&
            near(wide(0, 0), expected / 2.0) &&
            near(wide(1, 1), expected);
    });

    // =========================================================
    // INVALID INPUT AND STATE PRESERVATION — 21 TESTS
    // =========================================================

    tests.run("Reject NaN azimuth change", []()
    {
        OrbitCamera camera;

        return rejectsWithoutChange<std::invalid_argument>(
            camera,
            [&]() { camera.orbit(NAN_VALUE, 0.0); }
        );
    });

    tests.run("Reject infinite elevation change", []()
    {
        OrbitCamera camera;

        return rejectsWithoutChange<std::invalid_argument>(
            camera,
            [&]() { camera.orbit(0.0, INFINITY_VALUE); }
        );
    });

    tests.run("Reject NaN horizontal pan", []()
    {
        OrbitCamera camera;

        return rejectsWithoutChange<std::invalid_argument>(
            camera,
            [&]() { camera.pan(NAN_VALUE, 0.0, 600.0); }
        );
    });

    tests.run("Reject infinite vertical pan", []()
    {
        OrbitCamera camera;

        return rejectsWithoutChange<std::invalid_argument>(
            camera,
            [&]() { camera.pan(0.0, INFINITY_VALUE, 600.0); }
        );
    });

    tests.run("Reject zero viewport height", []()
    {
        OrbitCamera camera;

        return rejectsWithoutChange<std::invalid_argument>(
            camera,
            [&]() { camera.pan(10.0, 10.0, 0.0); }
        );
    });

    tests.run("Reject negative viewport height", []()
    {
        OrbitCamera camera;

        return rejectsWithoutChange<std::invalid_argument>(
            camera,
            [&]() { camera.pan(10.0, 10.0, -600.0); }
        );
    });

    tests.run("Reject infinite viewport height", []()
    {
        OrbitCamera camera;

        return rejectsWithoutChange<std::invalid_argument>(
            camera,
            [&]()
            {
                camera.pan(
                    10.0, 10.0, INFINITY_VALUE
                );
            }
        );
    });

    tests.run("Reject pan displacement overflow", []()
    {
        OrbitCamera camera;

        return rejectsWithoutChange<std::overflow_error>(
            camera,
            [&]()
            {
                camera.pan(MAX_DOUBLE, 0.0, 1.0);
            }
        );
    });

    tests.run("Reject NaN zoom input", []()
    {
        OrbitCamera camera;

        return rejectsWithoutChange<std::invalid_argument>(
            camera,
            [&]() { camera.zoom(NAN_VALUE); }
        );
    });

    tests.run("Reject infinite zoom input", []()
    {
        OrbitCamera camera;

        return rejectsWithoutChange<std::invalid_argument>(
            camera,
            [&]() { camera.zoom(INFINITY_VALUE); }
        );
    });

    tests.run("Reject inverted bounding box", []()
    {
        OrbitCamera camera;

        const AABB bounds{
            {10.0, 0.0, 0.0},
            {0.0, 10.0, 10.0}
        };

        return rejectsWithoutChange<std::invalid_argument>(
            camera,
            [&]() { camera.fitToBounds(bounds, 1.0); }
        );
    });

    tests.run("Reject non-finite bounding box", []()
    {
        OrbitCamera camera;

        const AABB bounds{
            {0.0, 0.0, 0.0},
            {10.0, INFINITY_VALUE, 10.0}
        };

        return rejectsWithoutChange<std::invalid_argument>(
            camera,
            [&]() { camera.fitToBounds(bounds, 1.0); }
        );
    });

    tests.run("Reject zero framing aspect ratio", []()
    {
        OrbitCamera camera;

        return rejectsWithoutChange<std::invalid_argument>(
            camera,
            [&]()
            {
                camera.fitToBounds(CUBE_BOUNDS, 0.0);
            }
        );
    });

    tests.run("Reject NaN framing aspect ratio", []()
    {
        OrbitCamera camera;

        return rejectsWithoutChange<std::invalid_argument>(
            camera,
            [&]()
            {
                camera.fitToBounds(
                    CUBE_BOUNDS,
                    NAN_VALUE
                );
            }
        );
    });

    tests.run("Reject framing beyond maximum orbital distance", []()
    {
        OrbitCamera camera;

        return rejectsWithoutChange<std::overflow_error>(
            camera,
            [&]()
            {
                camera.fitToBounds(
                    CUBE_BOUNDS,
                    1e-8
                );
            }
        );
    });

    tests.run("Reject unrepresentable scene distance limits", []()
    {
        OrbitCamera camera;

        const AABB bounds{
            {-1e306, -1e306, -1e306},
            {1e306, 1e306, 1e306}
        };

        return rejectsWithoutChange<std::overflow_error>(
            camera,
            [&]() { camera.fitToBounds(bounds, 1.0); }
        );
    });

    tests.run("Reject numerically singular world position", []()
    {
        OrbitCamera camera;

        // At this coordinate magnitude, adding the
        // point-sized framing distance cannot produce
        // a distinct Cartesian camera position.
        const AABB bounds{
            {1e20, 1e20, 1e20},
            {1e20, 1e20, 1e20}
        };

        return rejectsWithoutChange<std::overflow_error>(
            camera,
            [&]() { camera.fitToBounds(bounds, 1.0); }
        );
    });

    tests.run("Reject zero projection aspect ratio", []()
    {
        OrbitCamera camera;

        return rejectsWithoutChange<std::invalid_argument>(
            camera,
            [&]()
            {
                (void)camera.projectionMatrix(0.0);
            }
        );
    });

    tests.run("Reject negative projection aspect ratio", []()
    {
        OrbitCamera camera;

        return rejectsWithoutChange<std::invalid_argument>(
            camera,
            [&]()
            {
                (void)camera.projectionMatrix(-1.0);
            }
        );
    });

    tests.run("Reject NaN projection aspect ratio", []()
    {
        OrbitCamera camera;

        return rejectsWithoutChange<std::invalid_argument>(
            camera,
            [&]()
            {
                (void)camera.projectionMatrix(NAN_VALUE);
            }
        );
    });

    tests.run("Reject projection coefficient overflow", []()
    {
        OrbitCamera camera;

        return rejectsWithoutChange<std::overflow_error>(
            camera,
            [&]()
            {
                (void)camera.projectionMatrix(1e-308);
            }
        );
    });

        // =========================================================
    // ADDITIONAL REFERENCE CLIPPING - 10 TESTS
    // =========================================================

    tests.run("Contained additional bounds preserve clipping", []()
    {
        const auto camera = makeAxisCamera();

        const auto original =
            camera.clippingPlanes();

        const auto extended =
            camera.clippingPlanes(CUBE_BOUNDS);

        // The reference cube already belongs to
        // the original padded clipping interval.
        return
            extended.nearPlane == original.nearPlane &&
            extended.farPlane == original.farPlane;
    });

    tests.run("Additional bounds extend only the near plane", []()
    {
        const auto camera = makeAxisCamera();

        const AABB bounds{
            {65.0, -5.0, -5.0},
            {75.0, 5.0, 5.0}
        };

        // With the camera at (85, 0, 0),
        // the depth interval is [10, 20] mm.
        const auto original =
            camera.clippingPlanes();

        const auto extended =
            camera.clippingPlanes(bounds);

        return
            near(extended.nearPlane, 9.5) &&
            extended.nearPlane < original.nearPlane &&
            extended.farPlane == original.farPlane;
    });

    tests.run("Additional bounds extend only the far plane", []()
    {
        const auto camera = makeAxisCamera();

        const AABB bounds{
            {-100.0, -5.0, -5.0},
            {-90.0, 5.0, 5.0}
        };

        // Expected depth interval: [175, 185] mm.
        // A five-percent far margin gives 194.25 mm.
        const auto original =
            camera.clippingPlanes();

        const auto extended =
            camera.clippingPlanes(bounds);

        return
            extended.nearPlane == original.nearPlane &&
            near(extended.farPlane, 194.25) &&
            extended.farPlane > original.farPlane;
    });

    tests.run("Additional bounds extend both clipping planes", []()
    {
        const auto camera = makeAxisCamera();

        const AABB bounds{
            {-100.0, -5.0, -5.0},
            {75.0, 5.0, 5.0}
        };

        // Expected depth interval: [10, 185] mm.
        const auto extended =
            camera.clippingPlanes(bounds);

        return
            near(extended.nearPlane, 9.5) &&
            near(extended.farPlane, 194.25);
    });

    tests.run("Bounds behind the camera preserve clipping", []()
    {
        const auto camera = makeAxisCamera();

        const AABB bounds{
            {90.0, -5.0, -5.0},
            {100.0, 5.0, 5.0}
        };

        // All reference depths are negative.
        const auto original =
            camera.clippingPlanes();

        const auto extended =
            camera.clippingPlanes(bounds);

        return
            extended.nearPlane == original.nearPlane &&
            extended.farPlane == original.farPlane;
    });

    tests.run("Bounds on the camera plane preserve clipping", []()
    {
        const auto camera = makeAxisCamera();

        const AABB bounds{
            {85.0, -5.0, -5.0},
            {85.0, 5.0, 5.0}
        };

        // All corners have zero camera-space depth.
        const auto original =
            camera.clippingPlanes();

        const auto extended =
            camera.clippingPlanes(bounds);

        return
            extended.nearPlane == original.nearPlane &&
            extended.farPlane == original.farPlane;
    });

    tests.run("Bounds crossing the camera plane use near floor", []()
    {
        const auto camera = makeAxisCamera();

        const AABB bounds{
            {80.0, -5.0, -5.0},
            {90.0, 5.0, 5.0}
        };

        // Expected depth interval: [-5, 5] mm.
        // The additional bounds cross the camera plane.
        const auto original =
            camera.clippingPlanes();

        const auto extended =
            camera.clippingPlanes(bounds);

        const double expectedFloor =
            1e-4 * REFERENCE_RADIUS;

        return
            near(extended.nearPlane, expectedFloor) &&
            extended.nearPlane > 0.0 &&
            extended.farPlane == original.farPlane;
    });

    tests.run("Positive reference depths respect near floor", []()
    {
        const auto camera = makeAxisCamera();

        const AABB bounds{
            {85.0 - 1e-5, -1.0, -1.0},
            {85.0 - 1e-5, 1.0, 1.0}
        };

        // All corners lie in front of the camera,
        // but their depth is smaller than the
        // permitted positive clipping floor.
        const auto extended =
            camera.clippingPlanes(bounds);

        return
            near(
                extended.nearPlane,
                1e-4 * REFERENCE_RADIUS
            ) &&
            extended.nearPlane > 1e-5 &&
            extended.farPlane > extended.nearPlane;
    });

    tests.run("Fixed reference grid extends clipping correctly", []()
    {
        const auto camera = makeAxisCamera();

        // These are the documented world-space
        // limits of the current grid and axes.
        const AABB bounds{
            {-50.0, -50.0, 0.0},
            {50.0, 50.0, 50.0}
        };

        // Depth interval: [35, 135] mm.
        // Near margin: 0.95 * 35 = 33.25 mm.
        // Far margin: 1.05 * 135 = 141.75 mm.
        const auto extended =
            camera.clippingPlanes(bounds);

        return
            near(extended.nearPlane, 33.25) &&
            near(extended.farPlane, 141.75);
    });

    tests.run("Reference depths remain valid after pan and orbit", []()
    {
        OrbitCamera camera;

        // Move sufficiently far away to keep both
        // the cube and reference bounds in front
        // of the camera during this test.
        camera.zoom(-8.0);
        camera.pan(50.0, -40.0, 600.0);
        camera.orbit(0.7, 0.2);

        const AABB bounds{
            {-50.0, -50.0, 0.0},
            {50.0, 50.0, 50.0}
        };

        const auto original =
            camera.clippingPlanes();

        const auto extended =
            camera.clippingPlanes(bounds);

        if (
            !std::isfinite(extended.nearPlane) ||
            !std::isfinite(extended.farPlane) ||
            extended.nearPlane <= 0.0 ||
            extended.farPlane <= extended.nearPlane ||
            extended.nearPlane > original.nearPlane ||
            extended.farPlane < original.farPlane
        )
        {
            return false;
        }

        const auto view =
            camera.viewMatrix();

        // Validate depth using the view matrix
        // rather than reproducing the production
        // forward-vector dot product calculation.
        for (const auto& point : corners(bounds))
        {
            const auto transformed = transform(
                view,
                {point.x, point.y, point.z, 1.0}
            );

            const double depth = -transformed.z;

            if (
                !std::isfinite(depth) ||
                depth < extended.nearPlane - EPSILON ||
                depth > extended.farPlane + EPSILON
            )
            {
                return false;
            }
        }

        // The original mesh must remain inside
        // the extended depth interval as well.
        for (const auto& point : corners(CUBE_BOUNDS))
        {
            const auto transformed = transform(
                view,
                {point.x, point.y, point.z, 1.0}
            );

            const double depth = -transformed.z;

            if (
                !std::isfinite(depth) ||
                depth < extended.nearPlane - EPSILON ||
                depth > extended.farPlane + EPSILON
            )
            {
                return false;
            }
        }

        return true;
    });

    // =========================================================
    // PROJECTION AND STATE PRESERVATION - 4 TESTS
    // =========================================================

    tests.run("Extended projection preserves focal coefficients", []()
    {
        const auto camera = makeAxisCamera();

        const AABB bounds{
            {-50.0, -50.0, 0.0},
            {50.0, 50.0, 50.0}
        };

        constexpr double aspectRatio = 1.5;

        const auto original =
            camera.projectionMatrix(aspectRatio);

        const auto extended =
            camera.projectionMatrix(
                aspectRatio,
                bounds
            );

        // Expanding the depth interval must not
        // modify the field of view or aspect ratio.
        return
            finiteMatrix(extended) &&
            near(extended(0, 0), original(0, 0)) &&
            near(extended(1, 1), original(1, 1)) &&
            near(extended(3, 2), -1.0) &&
            near(extended(3, 3), 0.0) &&
            extended.elements() != original.elements();
    });

    tests.run("Extended clipping planes map to NDC boundaries", []()
    {
        const auto camera = makeAxisCamera();

        const AABB bounds{
            {-50.0, -50.0, 0.0},
            {50.0, 50.0, 50.0}
        };

        const auto planes =
            camera.clippingPlanes(bounds);

        const auto projection =
            camera.projectionMatrix(1.5, bounds);

        const auto nearPoint = transform(
            projection,
            {0.0, 0.0, -planes.nearPlane, 1.0}
        );

        const auto farPoint = transform(
            projection,
            {0.0, 0.0, -planes.farPlane, 1.0}
        );

        if (
            nearPoint.w <= 0.0 ||
            farPoint.w <= 0.0 ||
            !near(nearPoint.z / nearPoint.w, -1.0) ||
            !near(farPoint.z / farPoint.w, 1.0)
        )
        {
            return false;
        }

        const auto vp = multiply(
            projection,
            camera.viewMatrix()
        );

        // Validate every reference corner against
        // the extended perspective depth interval.
        //
        // Horizontal and vertical NDC coordinates
        // are intentionally not constrained here:
        // spatial references need not fit the screen.
        for (const auto& point : corners(bounds))
        {
            const auto clip = transform(
                vp,
                {point.x, point.y, point.z, 1.0}
            );

            if (
                !std::isfinite(clip.w) ||
                clip.w <= 0.0
            )
            {
                return false;
            }

            const double ndcDepth = clip.z / clip.w;

            if (
                !std::isfinite(ndcDepth) ||
                std::abs(ndcDepth) > 1.0 + EPSILON
            )
            {
                return false;
            }
        }

        return true;
    });

    tests.run("Additional clipping preserves original camera state", []()
    {
        OrbitCamera camera;

        camera.orbit(0.4, -0.2);
        camera.pan(80.0, 40.0, 600.0);
        camera.zoom(-2.0);

        const OrbitCamera previous = camera;

        const AABB bounds{
            {-500.0, -500.0, 0.0},
            {500.0, 500.0, 500.0}
        };

        (void)camera.clippingPlanes(bounds);

        (void)camera.projectionMatrix(
            1.5,
            bounds
        );

        // Compare the complete observable original
        // state, including its non-extended projection.
        return sameState(camera, previous);
    });

    tests.run("Additional bounds do not affect framing or zoom limits", []()
    {
        OrbitCamera camera;
        OrbitCamera control;

        const AABB bounds{
            {-500.0, -500.0, 0.0},
            {500.0, 500.0, 500.0}
        };

        (void)camera.projectionMatrix(1.5, bounds);

        camera.fitToBounds(CUBE_BOUNDS, 1.5);
        control.fitToBounds(CUBE_BOUNDS, 1.5);

        if (!sameState(camera, control))
        {
            return false;
        }

        (void)camera.clippingPlanes(bounds);

        camera.zoom(MAX_DOUBLE);
        control.zoom(MAX_DOUBLE);

        if (
            !sameState(camera, control) ||
            !near(
                camera.distance(),
                0.02 * REFERENCE_RADIUS
            )
        )
        {
            return false;
        }

        (void)camera.projectionMatrix(1.5, bounds);

        camera.zoom(-MAX_DOUBLE);
        control.zoom(-MAX_DOUBLE);

        return
            sameState(camera, control) &&
            near(
                camera.distance(),
                10000.0 * REFERENCE_RADIUS
            );
    });

    // =========================================================
    // ADDITIONAL CLIPPING ERRORS - 6 TESTS
    // =========================================================

    tests.run("Reject inverted additional bounds", []()
    {
        OrbitCamera camera;

        const AABB bounds{
            {10.0, -5.0, 0.0},
            {0.0, 5.0, 10.0}
        };

        return
            rejectsWithoutChange<std::invalid_argument>(
                camera,
                [&]()
                {
                    (void)camera.clippingPlanes(bounds);
                }
            );
    });

    tests.run("Reject NaN additional bounds", []()
    {
        OrbitCamera camera;

        const AABB bounds{
            {NAN_VALUE, -5.0, 0.0},
            {10.0, 5.0, 10.0}
        };

        return
            rejectsWithoutChange<std::invalid_argument>(
                camera,
                [&]()
                {
                    (void)camera.clippingPlanes(bounds);
                }
            );
    });

    tests.run("Reject infinite additional projection bounds", []()
    {
        OrbitCamera camera;

        const AABB bounds{
            {-10.0, -10.0, 0.0},
            {10.0, 10.0, INFINITY_VALUE}
        };

        return
            rejectsWithoutChange<std::invalid_argument>(
                camera,
                [&]()
                {
                    (void)camera.projectionMatrix(
                        1.0,
                        bounds
                    );
                }
            );
    });

    tests.run("Reject invalid extended projection aspect ratios", []()
    {
        OrbitCamera camera;

        const AABB bounds{
            {-50.0, -50.0, 0.0},
            {50.0, 50.0, 50.0}
        };

        // Every invalid aspect ratio must be
        // rejected without modifying camera state.
        const std::array<double, 4> invalidRatios{
            0.0,
            -1.0,
            NAN_VALUE,
            INFINITY_VALUE
        };

        for (const double ratio : invalidRatios)
        {
            if (
                !rejectsWithoutChange<std::invalid_argument>(
                    camera,
                    [&]()
                    {
                        (void)camera.projectionMatrix(
                            ratio,
                            bounds
                        );
                    }
                )
            )
            {
                return false;
            }
        }

        return true;
    });

    tests.run("Reject unrepresentable extended far plane", []()
    {
        auto camera = makeAxisCamera();

        const AABB bounds{
            {-MAX_DOUBLE, 0.0, 0.0},
            {-MAX_DOUBLE, 0.0, 0.0}
        };

        // A finite extreme reference position may
        // require a depth or padded far distance
        // outside the representable double range.
        return
            rejectsWithoutChange<std::overflow_error>(
                camera,
                [&]()
                {
                    (void)camera.clippingPlanes(bounds);
                }
            );
    });

    tests.run("Reject extended projection coefficient overflow", []()
    {
        OrbitCamera camera;

        const AABB bounds{
            {-50.0, -50.0, 0.0},
            {50.0, 50.0, 50.0}
        };

        // The aspect ratio is positive and finite,
        // but the required horizontal focal scale
        // exceeds the representable double range.
        return
            rejectsWithoutChange<std::overflow_error>(
                camera,
                [&]()
                {
                    (void)camera.projectionMatrix(
                        1e-308,
                        bounds
                    );
                }
            );
    });

    return tests.finish();
}