#pragma once

#include "math/Vector.hpp"
#include "math/Matrix.hpp"
#include "geometry/MeshGeometry.hpp"

namespace slicer::camera
{
    /**
     * @brief Perspective clipping distances.
     *
     * Both distances are measured in millimeters
     * along the forward camera direction.
     */
    struct ClippingPlanes
    {
        double nearPlane = 0.0;
        double farPlane = 0.0;
    };

    /**
     * @brief Represents an interactive orbital camera.
     *
     * Uses a right-handed Cartesian coordinate system
     * with Z pointing upwards.
     *
     * The camera position is determined by its target,
     * orbital distance, azimuth and elevation.
     *
     * Positions and distances are expressed in millimeters.
     * Angles are expressed in radians.
     *
     * Camera operations do not modify mesh geometry.
     *
     * The camera maintains a reference bounding sphere
     * for adaptive clipping and distance constraints.
     *
     * Independent of Qt and OpenGL.
     */
    class OrbitCamera
    {
    public:
        /**
         * @brief Constructs the reference orbital camera.
         *
         * Initial target: (0, 0, 0).
         * Initial position: approximately (45, -60, 40).
         *
         * The initial reference sphere encloses
         * the 20 mm reference cube.
         */
        OrbitCamera();

        /**
         * @brief Returns the current orbital target.
         * @return Target position in world coordinates (mm).
         */
        math::Vector3 target() const noexcept;

        /**
         * @brief Calculates the Cartesian camera position.
         * @return Camera position in world coordinates (mm).
         *
         * @throws std::overflow_error if the calculated
         *         position is not representable.
         */
        math::Vector3 position() const;

        /**
         * @brief Returns the distance from camera to target.
         * @return Orbital distance in millimeters.
         */
        double distance() const noexcept;

        /**
         * @brief Returns the orbital azimuth.
         * @return Angle in radians, within [-pi, pi].
         */
        double azimuth() const noexcept;

        /**
         * @brief Returns the orbital elevation.
         * @return Angle in radians, bounded away from the poles.
         */
        double elevation() const noexcept;

        /**
         * @brief Returns the vertical perspective field of view.
         * @return Field of view in radians.
         */
        double verticalFovRadians() const noexcept;

        /**
         * @brief Rotates the camera around its current target.
         *
         * @param deltaAzimuthRadians Horizontal angular change.
         * @param deltaElevationRadians Vertical angular change.
         *
         * Azimuth is periodically wrapped.
         * Elevation is clamped to avoid singular view directions.
         *
         * The target and orbital distance remain unchanged.
         *
         * @throws std::invalid_argument for non-finite arguments.
         * @throws std::overflow_error if the resulting camera
         *         state is not numerically representable.
         *
         * The previous state is preserved on failure.
         */
        void orbit(
            double deltaAzimuthRadians,
            double deltaElevationRadians
        );

        /**
         * @brief Translates the camera in its viewing plane.
         *
         * @param deltaXPixels Horizontal mouse displacement.
         * @param deltaYPixels Vertical mouse displacement.
         * @param viewportHeight Viewport height in logical pixels.
         *
         * Screen coordinates increase rightwards and downwards.
         * The scene follows the mouse displacement at the
         * orbital target depth.
         *
         * The orbital distance and angles remain unchanged.
         *
         * @throws std::invalid_argument for non-finite arguments
         *         or a non-positive viewport height.
         * @throws std::overflow_error if the translation
         *         exceeds the supported numeric range.
         *
         * The previous state is preserved on failure.
         */
        void pan(
            double deltaXPixels,
            double deltaYPixels,
            double viewportHeight
        );

        /**
         * @brief Changes the orbital distance exponentially.
         *
         * @param wheelSteps Normalized mouse wheel displacement.
         *
         * Positive values move the camera towards the target.
         * Negative values move the camera away from the target.
         *
         * Distance limits are relative to the reference sphere.
         * The field of view, target and angles remain unchanged.
         *
         * @throws std::invalid_argument for non-finite input.
         * @throws std::overflow_error if the resulting camera
         *         state is not numerically representable.
         *
         * The previous state is preserved on failure.
         */
        void zoom(double wheelSteps);

        /**
         * @brief Frames an axis-aligned bounding box.
         *
         * @param bounds Geometry bounds in world coordinates (mm).
         * @param aspectRatio Viewport width divided by height.
         *
         * Uses a conservative bounding sphere and the
         * smaller horizontal or vertical field of view.
         *
         * Updates the orbital target, reference sphere
         * and orbital distance while preserving orientation.
         *
         * Point-sized bounds use a fallback reference radius.
         *
         * @throws std::invalid_argument if the bounds or
         *         aspect ratio are invalid.
         * @throws std::overflow_error if the required camera
         *         state exceeds the supported numeric range.
         *
         * The previous state is preserved on failure.
         */
        void fitToBounds(
            const geometry::AABB& bounds,
            double aspectRatio
        );

        /**
         * @brief Calculates adaptive perspective clipping planes.
         *
         * Uses the reference sphere, camera direction
         * and orbital distance.
         *
         * A positive near-plane floor avoids zero or
         * excessively small clipping distances.
         *
         * Geometry intersecting the near plane may be
         * clipped when zooming inside the reference sphere.
         *
         * @return Positive near and far clipping distances.
         */
        ClippingPlanes clippingPlanes() const;

        /**
         * @brief Extends the adaptive clipping range to
         *        include additional spatial references.
         *
         * @param additionalBounds Additional world-space
         *        bounding box in millimeters.
         *
         * Calculates the signed camera-space depth of
         * all eight bounding box corners.
         *
         * Extends the original clipping interval when
         * necessary, without changing the orbital state.
         *
         * Additional bounds do not affect the orbital
         * target, zoom constraints or automatic framing.
         *
         * Bounds entirely behind or on the camera plane
         * do not modify the original clipping interval.
         *
         * A positive near-plane floor is preserved.
         * References intersecting this plane may be clipped.
         *
         * @return Extended near and far clipping distances.
         *
         * @throws std::invalid_argument if the additional
         *         bounding box is invalid.
         * @throws std::overflow_error if depth calculations
         *         or clipping distances are not representable.
         *
         * Time complexity: O(1).
         * Space complexity: O(1).
         */
        ClippingPlanes clippingPlanes(
            const geometry::AABB& additionalBounds
        ) const;

        /**
         * @brief Calculates the world-to-camera transformation.
         *
         * @return View matrix using column-vector mathematics.
         */
        math::Matrix4 viewMatrix() const;

        /**
         * @brief Calculates the perspective projection matrix.
         *
         * @param aspectRatio Viewport width divided by height.
         *
         * @return OpenGL-compatible perspective matrix.
         *
         * Uses adaptive clipping planes and the fixed
         * vertical field of view.
         *
         * @throws std::invalid_argument for an invalid aspect ratio.
         * @throws std::overflow_error if projection coefficients
         *         exceed the supported numeric range.
         */
        math::Matrix4 projectionMatrix(
            double aspectRatio
        ) const;

        /**
         * @brief Calculates a perspective projection including
         *        additional spatial references.
         *
         * @param aspectRatio Viewport width divided by height.
         * @param additionalBounds Additional world-space
         *        bounding box in millimeters.
         *
         * Uses the existing field of view and extends
         * the clipping interval when required.
         *
         * Does not modify any camera state.
         *
         * @return OpenGL-compatible perspective matrix.
         *
         * @throws std::invalid_argument if the aspect ratio
         *         or additional bounds are invalid.
         * @throws std::overflow_error if clipping distances
         *         or projection coefficients are not representable.
         */
        math::Matrix4 projectionMatrix(
            double aspectRatio,
            const geometry::AABB& additionalBounds
        ) const;

    private:
        double minimumDistance() const noexcept;

        double maximumDistance() const noexcept;

        void validateState() const;

        math::Vector3 m_target{};

        // The reference geometry center remains fixed
        // during orbital rotation, pan and zoom.
        math::Vector3 m_sceneCenter{};

        double m_sceneRadius;

        double m_distance;

        double m_azimuth;

        double m_elevation;
    };
}