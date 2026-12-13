#include "OrbitCamera.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>

namespace slicer::camera
{
    namespace
    {
        constexpr double PI = std::numbers::pi;

        constexpr double TWO_PI = 2.0 * PI;

        constexpr double FOV_Y = PI / 4.0;

        constexpr double MAX_ELEVATION =
            89.0 * PI / 180.0;

        constexpr double ZOOM_SENSITIVITY = 0.15;

        constexpr double FIT_MARGIN = 1.10;

        constexpr double MIN_DISTANCE_FACTOR = 0.02;

        constexpr double MAX_DISTANCE_FACTOR = 10000.0;

        constexpr double MIN_SCENE_RADIUS_MM = 1e-6;

        constexpr double POINT_SCENE_RADIUS_MM = 1.0;

        constexpr double NEAR_RADIUS_FACTOR = 1e-4;

        constexpr double NEAR_DISTANCE_FACTOR = 1e-6;

        // Additional depth margins keep reference
        // endpoints away from the clipping boundaries.
        constexpr double REFERENCE_NEAR_MARGIN = 0.95;

        constexpr double REFERENCE_FAR_MARGIN = 1.05;

        constexpr math::Vector3 WORLD_UP{
            0.0, 0.0, 1.0
        };

        /**
         * @brief Calculates the positive near-plane floor.
         *
         * @param sceneRadius Reference geometry radius in mm.
         * @param distance Orbital distance in mm.
         *
         * Both clipping interfaces share this numerical
         * policy to preserve consistent depth constraints.
         */
        double nearPlaneFloor(
            double sceneRadius,
            double distance
        ) noexcept
        {
            return std::max(
                NEAR_RADIUS_FACTOR * sceneRadius,
                NEAR_DISTANCE_FACTOR * distance
            );
        }

        // =====================================================
        // INPUT VALIDATION
        // =====================================================

        bool isFinite(
            const math::Vector3& vector
        )
        {
            return
                std::isfinite(vector.x) &&
                std::isfinite(vector.y) &&
                std::isfinite(vector.z);
        }

        void validateAspectRatio(
            double aspectRatio
        )
        {
            if (
                !std::isfinite(aspectRatio) ||
                aspectRatio <= 0.0
            )
            {
                throw std::invalid_argument(
                    "Viewport aspect ratio must be finite and positive."
                );
            }
        }

        void validateBounds(
            const geometry::AABB& bounds
        )
        {
            if (
                !isFinite(bounds.minimum) ||
                !isFinite(bounds.maximum) ||
                bounds.minimum.x > bounds.maximum.x ||
                bounds.minimum.y > bounds.maximum.y ||
                bounds.minimum.z > bounds.maximum.z
            )
            {
                throw std::invalid_argument(
                    "Camera bounds must be finite and correctly ordered."
                );
            }
        }
    }

    // =========================================================
    // INITIALIZATION
    // =========================================================

    OrbitCamera::OrbitCamera()
        : m_sceneRadius(std::sqrt(300.0)),
          m_distance(85.0),
          m_azimuth(std::atan2(-60.0, 45.0)),
          m_elevation(std::asin(40.0 / 85.0))
    {
        validateState();
    }

    // =========================================================
    // CAMERA STATE ACCESS
    // =========================================================

    math::Vector3 OrbitCamera::target() const noexcept
    {
        return m_target;
    }

    math::Vector3 OrbitCamera::position() const
    {
        // Convert spherical orbital coordinates
        // into a Cartesian displacement from the target.
        const double horizontalRadius =
            m_distance * std::cos(m_elevation);

        const math::Vector3 eye{
            m_target.x +
                horizontalRadius * std::cos(m_azimuth),

            m_target.y +
                horizontalRadius * std::sin(m_azimuth),

            m_target.z +
                m_distance * std::sin(m_elevation)
        };

        if (!isFinite(eye))
        {
            throw std::overflow_error(
                "Camera position exceeds the numeric range."
            );
        }

        return eye;
    }

    double OrbitCamera::distance() const noexcept
    {
        return m_distance;
    }

    double OrbitCamera::azimuth() const noexcept
    {
        return m_azimuth;
    }

    double OrbitCamera::elevation() const noexcept
    {
        return m_elevation;
    }

    double OrbitCamera::verticalFovRadians() const noexcept
    {
        return FOV_Y;
    }

    // =========================================================
    // ORBITAL ROTATION
    // =========================================================

    void OrbitCamera::orbit(
        double deltaAzimuthRadians,
        double deltaElevationRadians
    )
    {
        if (
            !std::isfinite(deltaAzimuthRadians) ||
            !std::isfinite(deltaElevationRadians)
        )
        {
            throw std::invalid_argument(
                "Orbital angle changes must be finite."
            );
        }

        OrbitCamera candidate = *this;

        // Reduce the input angle before addition to
        // avoid unbounded angular accumulation.
        const double wrappedDelta =
            std::remainder(
                deltaAzimuthRadians,
                TWO_PI
            );

        candidate.m_azimuth =
            std::remainder(
                m_azimuth + wrappedDelta,
                TWO_PI
            );

        // Prevent the camera forward direction
        // from becoming parallel to WORLD_UP.
        candidate.m_elevation =
            std::clamp(
                m_elevation + deltaElevationRadians,
                -MAX_ELEVATION,
                MAX_ELEVATION
            );

        candidate.validateState();

        *this = candidate;
    }

    // =========================================================
    // CAMERA PAN
    // =========================================================

    void OrbitCamera::pan(
        double deltaXPixels,
        double deltaYPixels,
        double viewportHeight
    )
    {
        if (
            !std::isfinite(deltaXPixels) ||
            !std::isfinite(deltaYPixels) ||
            !std::isfinite(viewportHeight) ||
            viewportHeight <= 0.0
        )
        {
            throw std::invalid_argument(
                "Invalid camera pan parameters."
            );
        }

        if (
            deltaXPixels == 0.0 &&
            deltaYPixels == 0.0
        )
        {
            return;
        }

        const math::Matrix4 view =
            viewMatrix();

        // The first two rows of the view matrix
        // contain the camera right and up vectors.
        const math::Vector3 right{
            view(0, 0),
            view(0, 1),
            view(0, 2)
        };

        const math::Vector3 up{
            view(1, 0),
            view(1, 1),
            view(1, 2)
        };

        // Convert logical screen pixels to millimeters
        // at the depth of the orbital target.
        const double millimetersPerPixel =
            (
                2.0 * std::tan(FOV_Y / 2.0) *
                m_distance
            ) / viewportHeight;

        if (
            !std::isfinite(millimetersPerPixel) ||
            millimetersPerPixel <= 0.0
        )
        {
            throw std::overflow_error(
                "Camera pan scale is not representable."
            );
        }

        // Screen Y increases downwards. Moving the camera
        // opposite to the screen displacement makes
        // the visible scene follow the mouse.
        const double horizontal =
            -deltaXPixels * millimetersPerPixel;

        const double vertical =
            deltaYPixels * millimetersPerPixel;

        if (
            !std::isfinite(horizontal) ||
            !std::isfinite(vertical)
        )
        {
            throw std::overflow_error(
                "Camera pan displacement exceeds the numeric range."
            );
        }

        OrbitCamera candidate = *this;

        candidate.m_target = {
            m_target.x +
                horizontal * right.x +
                vertical * up.x,

            m_target.y +
                horizontal * right.y +
                vertical * up.y,

            m_target.z +
                horizontal * right.z +
                vertical * up.z
        };

        // Only the orbital target moves.
        // The reference geometry remains stationary.
        candidate.validateState();

        *this = candidate;
    }

    // =========================================================
    // EXPONENTIAL ZOOM
    // =========================================================

    void OrbitCamera::zoom(
        double wheelSteps
    )
    {
        if (!std::isfinite(wheelSteps))
        {
            throw std::invalid_argument(
                "Camera zoom input must be finite."
            );
        }

        if (wheelSteps == 0.0)
        {
            return;
        }

        const double minimum =
            minimumDistance();

        const double maximum =
            maximumDistance();

        // Evaluate exponential zoom in logarithmic
        // space so extreme wheel input cannot cause
        // premature exponential overflow or underflow.
        const double logarithmicDistance =
            std::log(m_distance) -
            ZOOM_SENSITIVITY * wheelSteps;

        OrbitCamera candidate = *this;

        if (
            logarithmicDistance <=
            std::log(minimum)
        )
        {
            candidate.m_distance = minimum;
        }
        else if (
            logarithmicDistance >=
            std::log(maximum)
        )
        {
            candidate.m_distance = maximum;
        }
        else
        {
            candidate.m_distance =
                std::clamp(
                    std::exp(logarithmicDistance),
                    minimum,
                    maximum
                );
        }

        candidate.validateState();

        *this = candidate;
    }

    // =========================================================
    // AUTOMATIC FRAMING
    // =========================================================

    void OrbitCamera::fitToBounds(
        const geometry::AABB& bounds,
        double aspectRatio
    )
    {
        validateBounds(bounds);

        validateAspectRatio(aspectRatio);

        const math::Vector3 center =
            bounds.center();

        // Use the largest distance from the computed
        // center to either endpoint along each axis.
        // This remains conservative if midpoint rounding
        // makes the two half-extents slightly different.
        const math::Vector3 halfExtents{
            std::max(
                center.x - bounds.minimum.x,
                bounds.maximum.x - center.x
            ),

            std::max(
                center.y - bounds.minimum.y,
                bounds.maximum.y - center.y
            ),

            std::max(
                center.z - bounds.minimum.z,
                bounds.maximum.z - center.z
            )
        };

        if (!isFinite(halfExtents))
        {
            throw std::overflow_error(
                "Camera bounds exceed the numeric range."
            );
        }

        const double radius =
            math::norm(halfExtents);

        if (!std::isfinite(radius))
        {
            throw std::overflow_error(
                "Bounding sphere radius exceeds the numeric range."
            );
        }

        // A positive reference radius is required even
        // for point-sized or extremely small geometry.
        const double referenceRadius =
            radius == 0.0
                ? POINT_SCENE_RADIUS_MM
                : std::max(
                    radius,
                    MIN_SCENE_RADIUS_MM
                  );

        const double verticalHalfAngle =
            FOV_Y / 2.0;

        const double horizontalHalfAngle =
            std::atan(
                aspectRatio *
                std::tan(verticalHalfAngle)
            );

        const double limitingHalfAngle =
            std::min(
                verticalHalfAngle,
                horizontalHalfAngle
            );

        const double sine =
            std::sin(limitingHalfAngle);

        if (
            !std::isfinite(sine) ||
            sine <= 0.0
        )
        {
            throw std::overflow_error(
                "Camera framing angle is not representable."
            );
        }

        // A sphere tangent to the limiting frustum
        // side requires distance = radius / sin(angle).
        // The margin provides additional framing space.
        const double framingDistance =
            referenceRadius * (FIT_MARGIN / sine);

        if (!std::isfinite(framingDistance))
        {
            throw std::overflow_error(
                "Camera framing distance exceeds the numeric range."
            );
        }

        OrbitCamera candidate = *this;

        candidate.m_target = center;

        candidate.m_sceneCenter = center;

        candidate.m_sceneRadius =
            referenceRadius;

        candidate.m_distance =
            framingDistance;

        // Preserve the current orbital orientation.
        // Reject unsupported framing states rather
        // than silently truncating the required distance.
        candidate.validateState();

        // Validate the actual requested projection
        // before committing the updated camera state.
        (void)candidate.projectionMatrix(
            aspectRatio
        );

        *this = candidate;
    }

    // =========================================================
    // ADAPTIVE CLIPPING PLANES
    // =========================================================

    ClippingPlanes OrbitCamera::clippingPlanes() const
    {
        const math::Vector3 eye =
            position();

        const math::Matrix4 view =
            viewMatrix();

        // The third row of the view matrix contains
        // the negative forward direction.
        const math::Vector3 forward{
            -view(2, 0),
            -view(2, 1),
            -view(2, 2)
        };

        const math::Vector3 centerDisplacement{
            m_sceneCenter.x - eye.x,
            m_sceneCenter.y - eye.y,
            m_sceneCenter.z - eye.z
        };

        if (!isFinite(centerDisplacement))
        {
            throw std::overflow_error(
                "Scene displacement exceeds the numeric range."
            );
        }

        // Signed depth of the reference sphere center
        // along the current camera forward direction.
        const double centerDepth =
            math::dot(
                forward,
                centerDisplacement
            );

        const double paddedRadius =
            FIT_MARGIN * m_sceneRadius;

        if (
            !std::isfinite(centerDepth) ||
            !std::isfinite(paddedRadius)
        )
        {
            throw std::overflow_error(
                "Camera clipping bounds exceed the numeric range."
            );
        }

        // Keep the near plane strictly positive.
        // The scale-dependent floor limits depth-buffer
        // precision loss when the camera enters the sphere.
        const double nearFloor =
            nearPlaneFloor(
                m_sceneRadius,
                m_distance
            );

        double nearPlane = nearFloor;

        if (centerDepth > paddedRadius)
        {
            const double frontDepth =
                centerDepth - paddedRadius;

            // Preserve a useful visible region around
            // the orbital target as well as the geometry.
            nearPlane = std::max(
                nearFloor,
                std::min(
                    frontDepth,
                    0.5 * m_distance
                )
            );
        }

        // Include both the reference geometry and
        // the region around the orbital target.
        const double farPlane =
            std::max(
                centerDepth,
                m_distance
            ) + paddedRadius;

        if (
            !std::isfinite(nearPlane) ||
            !std::isfinite(farPlane) ||
            nearPlane <= 0.0 ||
            farPlane <= nearPlane
        )
        {
            throw std::overflow_error(
                "Camera clipping planes are not representable."
            );
        }

        return {
            nearPlane,
            farPlane
        };
    }

        ClippingPlanes OrbitCamera::clippingPlanes(
        const geometry::AABB& additionalBounds
    ) const
    {
        validateBounds(additionalBounds);

        // Start with the existing geometry-dependent
        // clipping interval. Additional references may
        // extend this interval but must not shrink it.
        ClippingPlanes planes =
            clippingPlanes();

        const math::Vector3 eye =
            position();

        const math::Matrix4 view =
            viewMatrix();

        const math::Vector3 forward{
            -view(2, 0),
            -view(2, 1),
            -view(2, 2)
        };

        const std::array<double, 2> xCoordinates{
            additionalBounds.minimum.x,
            additionalBounds.maximum.x
        };

        const std::array<double, 2> yCoordinates{
            additionalBounds.minimum.y,
            additionalBounds.maximum.y
        };

        const std::array<double, 2> zCoordinates{
            additionalBounds.minimum.z,
            additionalBounds.maximum.z
        };

        double minimumDepth =
            std::numeric_limits<double>::infinity();

        double maximumDepth =
            -std::numeric_limits<double>::infinity();

        // Camera-space depth is an affine function
        // of world-space position. Its extrema over
        // an AABB occur at the box corners.
        for (const double x : xCoordinates)
        {
            for (const double y : yCoordinates)
            {
                for (const double z : zCoordinates)
                {
                    const math::Vector3 displacement{
                        x - eye.x,
                        y - eye.y,
                        z - eye.z
                    };

                    if (!isFinite(displacement))
                    {
                        throw std::overflow_error(
                            "Reference displacement exceeds "
                            "the numeric range."
                        );
                    }

                    const double depth =
                        math::dot(
                            forward,
                            displacement
                        );

                    if (!std::isfinite(depth))
                    {
                        throw std::overflow_error(
                            "Reference depth exceeds "
                            "the numeric range."
                        );
                    }

                    minimumDepth =
                        std::min(
                            minimumDepth,
                            depth
                        );

                    maximumDepth =
                        std::max(
                            maximumDepth,
                            depth
                        );
                }
            }
        }

        // References entirely behind or on the camera
        // plane cannot become visible by extending
        // the positive perspective clipping interval.
        if (maximumDepth <= 0.0)
        {
            return planes;
        }

        const double nearFloor =
            nearPlaneFloor(
                m_sceneRadius,
                m_distance
            );

        if (minimumDepth <= 0.0)
        {
            // The additional bounding box intersects
            // the camera plane. Preserve the positive
            // floor instead of using a negative near plane.
            planes.nearPlane = nearFloor;
        }
        else
        {
            // Lower the near plane only when needed
            // to include the front of the reference bounds.
            const double referenceNear =
                REFERENCE_NEAR_MARGIN *
                minimumDepth;

            planes.nearPlane =
                std::max(
                    nearFloor,
                    std::min(
                        planes.nearPlane,
                        referenceNear
                    )
                );
        }

        // Extend the far plane to include the
        // farthest reference depth with a safety margin.
        const double referenceFar =
            REFERENCE_FAR_MARGIN *
            maximumDepth;

        if (!std::isfinite(referenceFar))
        {
            throw std::overflow_error(
                "Reference far plane exceeds "
                "the numeric range."
            );
        }

        planes.farPlane =
            std::max(
                planes.farPlane,
                referenceFar
            );

        if (
            !std::isfinite(planes.nearPlane) ||
            !std::isfinite(planes.farPlane) ||
            planes.nearPlane <= 0.0 ||
            planes.farPlane <= planes.nearPlane
        )
        {
            throw std::overflow_error(
                "Extended clipping planes are "
                "not representable."
            );
        }

        return planes;
    }

    // =========================================================
    // VIEW AND PROJECTION MATRICES
    // =========================================================

    math::Matrix4 OrbitCamera::viewMatrix() const
    {
        return math::lookAt(
            position(),
            m_target,
            WORLD_UP
        );
    }

    math::Matrix4 OrbitCamera::projectionMatrix(
        double aspectRatio
    ) const
    {
        validateAspectRatio(aspectRatio);

        const ClippingPlanes planes =
            clippingPlanes();

        return math::perspective(
            FOV_Y,
            aspectRatio,
            planes.nearPlane,
            planes.farPlane
        );
    }

        math::Matrix4 OrbitCamera::projectionMatrix(
        double aspectRatio,
        const geometry::AABB& additionalBounds
    ) const
    {
        validateAspectRatio(aspectRatio);

        const ClippingPlanes planes =
            clippingPlanes(additionalBounds);

        // Preserve the existing field of view.
        // Only the perspective depth interval is extended.
        return math::perspective(
            FOV_Y,
            aspectRatio,
            planes.nearPlane,
            planes.farPlane
        );
    }

    // =========================================================
    // CAMERA STATE CONSTRAINTS
    // =========================================================

    double OrbitCamera::minimumDistance() const noexcept
    {
        return
            MIN_DISTANCE_FACTOR *
            m_sceneRadius;
    }

    double OrbitCamera::maximumDistance() const noexcept
    {
        return
            MAX_DISTANCE_FACTOR *
            m_sceneRadius;
    }

    void OrbitCamera::validateState() const
    {
        const double minimum =
            minimumDistance();

        const double maximum =
            maximumDistance();

        if (
            !isFinite(m_target) ||
            !isFinite(m_sceneCenter) ||
            !std::isfinite(m_sceneRadius) ||
            !std::isfinite(m_distance) ||
            !std::isfinite(m_azimuth) ||
            !std::isfinite(m_elevation) ||
            !std::isfinite(minimum) ||
            !std::isfinite(maximum) ||
            m_sceneRadius <= 0.0 ||
            minimum <= 0.0 ||
            maximum <= minimum ||
            m_distance < minimum ||
            m_distance > maximum ||
            m_azimuth < -PI ||
            m_azimuth > PI ||
            m_elevation < -MAX_ELEVATION ||
            m_elevation > MAX_ELEVATION
        )
        {
            throw std::overflow_error(
                "Camera state exceeds the supported numeric range."
            );
        }

        // Projection validation also verifies the
        // Cartesian eye position, view matrix and
        // adaptive clipping distances.
        try
        {
            (void)projectionMatrix(1.0);
        }
        catch (const std::invalid_argument&)
        {
            // A valid orbital state may become numerically
            // singular when Cartesian coordinates lose
            // precision at extreme world positions.
            throw std::overflow_error(
                "Camera view is not numerically representable."
            );
        }
    }
}