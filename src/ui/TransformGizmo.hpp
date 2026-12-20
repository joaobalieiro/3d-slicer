#pragma once

#include <QColor>
#include <QFont>
#include <QPainter>
#include <QPaintEvent>
#include <QPen>
#include <QPointF>
#include <QPolygonF>
#include <QString>
#include <QWidget>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <exception>
#include <numbers>
#include <optional>

#include "camera/OrbitCamera.hpp"
#include "scene/Transform.hpp"

/**
 * @brief Screen-space transformation gizmo.
 *
 * Displays world-aligned translation arrows and rotation
 * rings around the selected object's transformed pivot.
 *
 * The overlay preserves the existing OpenGL rendering
 * pipeline and does not own mesh or GPU resources.
 *
 * Mouse events remain available to the underlying viewport.
 *
 * All dimensional constants are expressed in logical
 * pixels, independently of the display pixel ratio.
 */
class TransformGizmo final : public QWidget
{
public:
    /**
     * @brief Immutable projection parameters captured
     *        at the beginning of an axial translation.
     *
     * The drag remains independent of subsequent graphical
     * updates and changes to the selected object's position.
     *
     * No mesh data or persistent object references are stored.
     */
    struct AxisDrag
    {
        // World axis index: X = 0, Y = 1, Z = 2.
        std::size_t axis = 0;

        // Normalized projected direction in logical pixels.
        QPointF direction;

        // Original positive camera-space pivot depth.
        double depth = 0.0;

        // Camera-space Z component of the world axis.
        double axisDepth = 0.0;

        // Perspective-adjusted displacement coefficient.
        double gain = 0.0;

        /**
         * @brief Converts cursor displacement into a signed
         *        world-space translation in millimeters.
         *
         * @param delta Cursor displacement from mouse press.
         *
         * @return Signed translation along the selected axis,
         *         or std::nullopt for unstable projections.
         *
         * The original projection is retained throughout
         * the drag to avoid cumulative numerical drift.
         *
         * Time complexity: O(1).
         * Auxiliary space complexity: O(1).
         */
        [[nodiscard]]
        std::optional<double> displacementMm(
            const QPointF& delta
        ) const noexcept
        {
            const double projected =
                QPointF::dotProduct(
                    delta,
                    direction
                );

            const double denominator =
                gain + projected * axisDepth;

            // Prevent crossing the projected vanishing
            // point or approaching a singular solution.
            if (
                !std::isfinite(projected) ||
                !std::isfinite(denominator) ||
                gain <= 0.0 ||
                denominator <=
                    gain * MIN_PROJECTION_RATIO
            )
            {
                return std::nullopt;
            }

            const double displacement =
                depth * projected / denominator;

            if (!std::isfinite(displacement))
            {
                return std::nullopt;
            }

            return displacement;
        }
    };

    /**
     * @brief Constructs a transparent graphical overlay.
     *
     * @param parent Viewport responsible for ownership.
     */
    explicit TransformGizmo(QWidget* parent)
        : QWidget(parent)
    {
        setObjectName(
            QStringLiteral("TransformGizmo")
        );

        setAttribute(
            Qt::WA_TransparentForMouseEvents,
            true
        );

        setAutoFillBackground(false);

        setFocusPolicy(Qt::NoFocus);
    }

    /**
     * @brief Synchronizes the overlay with the current scene.
     *
     * @param camera Active orbital camera.
     * @param transform Selected object transformation.
     *
     * A null transformation clears the visible gizmo.
     *
     * Repainting is requested only when the projected
     * representation changes.
     *
     * Time complexity: O(1).
     * Auxiliary space complexity: O(1).
     */
    void synchronize(
        const slicer::camera::OrbitCamera& camera,
        const slicer::scene::Transform* transform
    )
    {
        if (parentWidget() &&
            geometry() != parentWidget()->rect())
        {
            setGeometry(parentWidget()->rect());
        }

        if (
            !transform ||
            width() <= 0 ||
            height() <= 0
        )
        {
            clearFrame();
            return;
        }

        try
        {
            const auto view = camera.viewMatrix();

            // Rotation and scaling preserve the local pivot.
            // Its world position therefore depends only
            // on the original pivot and world translation.
            const auto pivot = slicer::math::add(
                transform->pivot(),
                transform->pose().translation
            );

            const auto cameraPivot =
                slicer::math::transformPoint(
                    view,
                    pivot
                );

            const double depth = -cameraPivot.z;

            if (
                !std::isfinite(depth) ||
                depth <= MIN_DEPTH
            )
            {
                clearFrame();
                return;
            }

            const double focal =
                0.5 * static_cast<double>(height()) /
                std::tan(
                    camera.verticalFovRadians() * 0.5
                );

            if (
                !std::isfinite(focal) ||
                focal <= AXIS_LENGTH
            )
            {
                clearFrame();
                return;
            }

            Frame candidate;

            candidate.view = view;

            candidate.focal = focal;

            candidate.depth = depth;

            candidate.center = QPointF(
                0.5 * width(),
                0.5 * height()
            );

            candidate.offset = QPointF(
                focal * cameraPivot.x / depth,
                -focal * cameraPivot.y / depth
            );

            if (
                !std::isfinite(candidate.offset.x()) ||
                !std::isfinite(candidate.offset.y())
            )
            {
                clearFrame();
                return;
            }

            if (
                m_frame &&
                m_frame->equivalent(candidate)
            )
            {
                return;
            }

            m_frame = candidate;

            update();
        }
        catch (const std::exception&)
        {
            clearFrame();
        }
    }

    // =========================================================
    // TRANSLATION AXIS PICKING
    // =========================================================

    /**
     * @brief Finds the closest visible translation axis.
     *
     * @param position Cursor position in logical pixels.
     *
     * @return Projection parameters for the selected axis,
     *         or std::nullopt when no axis is sufficiently
     *         close to the cursor.
     *
     * Uses the same projected endpoints as the graphical
     * representation, preserving consistency between
     * rendering and interaction.
     *
     * The central pivot region remains available for
     * unrestricted planar translation.
     *
     * Time complexity: O(1).
     * Auxiliary space complexity: O(1).
     */
    [[nodiscard]]
    std::optional<AxisDrag> pickTranslationAxis(
        const QPointF& position
    ) const
    {
        if (!m_frame)
        {
            return std::nullopt;
        }

        const auto& frame = *m_frame;

        const QPointF origin = frame.origin();

        const QPointF relative =
            position - origin;

        const double pivotDistance =
            std::hypot(
                relative.x(),
                relative.y()
            );

        if (
            !std::isfinite(pivotDistance) ||
            pivotDistance < PIVOT_EXCLUSION_RADIUS
        )
        {
            return std::nullopt;
        }

        std::optional<AxisDrag> result;

        double closestDistance = AXIS_PICK_RADIUS;

        for (std::size_t axis = 0; axis < 3; ++axis)
        {
            // Reuse the exact graphical projection.
            const QPointF endpoint = frame.project(
                axisVector(axis, AXIS_LENGTH)
            );

            const QPointF segment =
                endpoint - origin;

            const double length =
                std::hypot(
                    segment.x(),
                    segment.y()
                );

            // An invisible axis must not remain selectable.
            if (
                !std::isfinite(length) ||
                length < MIN_AXIS_LENGTH
            )
            {
                continue;
            }

            const QPointF direction =
                segment / length;

            const double projection =
                QPointF::dotProduct(
                    relative,
                    direction
                );

            // Restrict the closest point to the visible
            // segment instead of its infinite extension.
            const double along = std::clamp(
                projection,
                0.0,
                length
            );

            const QPointF closestPoint =
                origin + direction * along;

            const QPointF difference =
                position - closestPoint;

            const double distance =
                std::hypot(
                    difference.x(),
                    difference.y()
                );

            if (
                !std::isfinite(distance) ||
                distance > closestDistance
            )
            {
                continue;
            }

            // =================================================
            // INVERSE PERSPECTIVE PARAMETERS
            // =================================================

            const auto cameraAxis =
                slicer::math::transformDirection(
                    frame.view,
                    axisVector(axis, 1.0)
                );

            const double horizontal =
                frame.focal * cameraAxis.x +
                frame.offset.x() * cameraAxis.z;

            const double vertical =
                -frame.focal * cameraAxis.y +
                frame.offset.y() * cameraAxis.z;

            const double projectedMagnitude =
                std::hypot(
                    horizontal,
                    vertical
                );

            // Account for the position at which the arrow
            // was grabbed, including perspective variation.
            const double gain =
                projectedMagnitude +
                along * cameraAxis.z;

            if (
                !std::isfinite(gain) ||
                gain <= 0.0
            )
            {
                continue;
            }

            closestDistance = distance;

            result = AxisDrag{
                axis,
                direction,
                frame.depth,
                cameraAxis.z,
                gain
            };
        }

        return result;
    }

    /**
     * @brief Updates the graphical axis highlight.
     *
     * @param axis Highlighted world axis or std::nullopt.
     *
     * Avoids unnecessary repaint requests when the
     * highlighted axis remains unchanged.
     */
    void setHighlightedAxis(
        std::optional<std::size_t> axis
    )
    {
        if (m_highlightedAxis == axis)
        {
            return;
        }

        m_highlightedAxis = axis;

        update();
    }

    /**
     * @brief Updates hover feedback from cursor coordinates.
     *
     * @param position Cursor position in logical pixels.
     */
    void updateHover(const QPointF& position)
    {
        const auto hit =
            pickTranslationAxis(position);

        if (hit)
        {
            setHighlightedAxis(hit->axis);
        }
        else
        {
            setHighlightedAxis(std::nullopt);
        }
    }

protected:
    /**
     * @brief Draws the projected transformation controls.
     *
     * Rotation rings are drawn before translation arrows
     * to preserve the visual priority of the arrows.
     */
    void paintEvent(QPaintEvent*) override
    {
        if (!m_frame)
        {
            return;
        }

        QPainter painter(this);

        painter.setRenderHint(
            QPainter::Antialiasing,
            true
        );

        painter.setRenderHint(
            QPainter::TextAntialiasing,
            true
        );

        const auto& frame = *m_frame;

        // Rotation rings.
        for (std::size_t axis = 0; axis < 3; ++axis)
        {
            drawRotationRing(
                painter,
                frame,
                axis
            );
        }

        // Translation arrows.
        for (std::size_t axis = 0; axis < 3; ++axis)
        {
            drawTranslationAxis(
                painter,
                frame,
                axis
            );
        }

        // Central transformation pivot.
        painter.setPen(
            QPen(QColor(35, 35, 35), 1.5)
        );

        painter.setBrush(
            QColor(245, 245, 245)
        );

        painter.drawEllipse(
            frame.origin(),
            PIVOT_RADIUS,
            PIVOT_RADIUS
        );
    }

private:
    // =========================================================
    // VISUAL CONFIGURATION
    // =========================================================

    static constexpr double AXIS_LENGTH = 82.0;

    static constexpr double RING_RADIUS = 52.0;

    static constexpr double ARROW_LENGTH = 13.0;

    static constexpr double ARROW_HALF_WIDTH = 5.0;

    static constexpr double PIVOT_RADIUS = 5.0;

    static constexpr double LABEL_OFFSET = 14.0;

    static constexpr double MIN_AXIS_LENGTH = 18.0;

    // Maximum cursor distance from the projected axis
    // segment, expressed in logical pixels.
    static constexpr double AXIS_PICK_RADIUS = 7.0;

    // Reserve the central pivot region for unrestricted
    // planar object manipulation.
    static constexpr double PIVOT_EXCLUSION_RADIUS = 9.0;

    // Reject unstable inverse perspective calculations
    // near the vanishing point of a projected axis.
    static constexpr double MIN_PROJECTION_RATIO = 0.05;

    static constexpr double MIN_DEPTH = 1.0e-9;

    static constexpr int RING_SEGMENTS = 96;

    // =========================================================
    // PROJECTED FRAME
    // =========================================================

    /**
     * @brief Immutable projection data for one visual state.
     *
     * Stores only camera and screen-space information.
     * No persistent reference to the selected object is kept.
     */
    struct Frame
    {
        slicer::math::Matrix4 view;

        QPointF center;

        QPointF offset;

        double focal = 0.0;

        // Positive camera-space distance to the world pivot.
        // Required to convert screen displacement into mm.
        double depth = 0.0;

        /**
         * @brief Returns the projected world-space pivot.
         */
        QPointF origin() const noexcept
        {
            return center + offset;
        }

        /**
         * @brief Detects unchanged projection data.
         */
        bool equivalent(const Frame& other) const
        {
            return
                center == other.center &&
                offset == other.offset &&
                focal == other.focal &&
                depth == other.depth &&
                view.elements() == other.view.elements();
        }

        /**
         * @brief Projects a world-aligned gizmo displacement.
         *
         * @param displacement Nominal logical-pixel displacement
         *        expressed along the world axes.
         *
         * @return Projected position in viewport coordinates.
         *
         * The perspective denominator accounts for the depth
         * variation of individual gizmo vertices.
         */
        QPointF project(
            const slicer::math::Vector3& displacement
        ) const
        {
            const auto direction =
                slicer::math::transformDirection(
                    view,
                    displacement
                );

            const double denominator =
                1.0 - direction.z / focal;

            return center + QPointF(
                (offset.x() + direction.x) /
                    denominator,

                (offset.y() - direction.y) /
                    denominator
            );
        }
    };

    // =========================================================
    // AXIS REPRESENTATION
    // =========================================================

    /**
     * @brief Returns the conventional axis color.
     */
    static QColor axisColor(std::size_t axis)
    {
        static const std::array<QColor, 3> colors{
            QColor(235, 65, 65),
            QColor(55, 205, 95),
            QColor(65, 135, 255)
        };

        return colors.at(axis);
    }

    /**
     * @brief Constructs a displacement along one world axis.
     */
    static slicer::math::Vector3 axisVector(
        std::size_t axis,
        double length
    )
    {
        switch (axis)
        {
            case 0:
                return {length, 0.0, 0.0};

            case 1:
                return {0.0, length, 0.0};

            default:
                return {0.0, 0.0, length};
        }
    }

    // =========================================================
    // TRANSLATION ARROWS
    // =========================================================

    /**
     * @brief Draws one translation arrow and its axis label.
     *
     * Nearly collapsed axes are omitted to prevent unstable
     * arrowhead orientation and overlapping labels.
     */
    void drawTranslationAxis(
        QPainter& painter,
        const Frame& frame,
        std::size_t axis
    ) const
    {
        const QPointF start = frame.origin();

        const QPointF end = frame.project(
            axisVector(axis, AXIS_LENGTH)
        );

        const QPointF delta = end - start;

        const double length = std::hypot(
            delta.x(),
            delta.y()
        );

        if (
            !std::isfinite(length) ||
            length < MIN_AXIS_LENGTH
        )
        {
            return;
        }

        const QPointF direction = delta / length;

        const QPointF perpendicular(
            -direction.y(),
            direction.x()
        );

        const QPointF base =
            end - direction * ARROW_LENGTH;

        // Highlight the active translation axis without
        // modifying the conventional rotation ring colors.
        const bool highlighted =
            m_highlightedAxis == axis;

        const QColor color = highlighted
            ? QColor(255, 220, 45)
            : axisColor(axis);

        painter.save();

        // Dark outline improves contrast against bright meshes.
        painter.setPen(
            QPen(
                QColor(20, 20, 20, 190),
                highlighted ? 7.0 : 5.0,
                Qt::SolidLine,
                Qt::RoundCap
            )
        );

        painter.drawLine(start, base);

        painter.setPen(
            QPen(
                color,
                highlighted ? 5.0 : 3.0,
                Qt::SolidLine,
                Qt::RoundCap
            )
        );

        painter.drawLine(start, base);

        // Construct the arrowhead in screen coordinates.
        QPolygonF arrow;

        arrow
            << end
            << base + perpendicular * ARROW_HALF_WIDTH
            << base - perpendicular * ARROW_HALF_WIDTH;

        painter.setPen(
            QPen(QColor(25, 25, 25), 1.0)
        );

        painter.setBrush(color);

        painter.drawPolygon(arrow);

        // Draw axis identification.
        static const std::array<QString, 3> labels{
            QStringLiteral("X"),
            QStringLiteral("Y"),
            QStringLiteral("Z")
        };

        const QPointF labelPosition =
            end + direction * LABEL_OFFSET;

        QFont font = painter.font();

        font.setBold(true);
        font.setPixelSize(13);

        painter.setFont(font);

        const QRectF labelRect(
            labelPosition.x() - 10.0,
            labelPosition.y() - 10.0,
            20.0,
            20.0
        );

        painter.setPen(color);

        painter.drawText(
            labelRect,
            Qt::AlignCenter,
            labels.at(axis)
        );

        painter.restore();
    }

    // =========================================================
    // ROTATION RINGS
    // =========================================================

    /**
     * @brief Draws a rotation ring perpendicular to one axis.
     *
     * Each ring is sampled in its corresponding world-space
     * coordinate plane before perspective projection.
     *
     * X rotation uses the YZ plane.
     * Y rotation uses the ZX plane.
     * Z rotation uses the XY plane.
     */
    static void drawRotationRing(
        QPainter& painter,
        const Frame& frame,
        std::size_t axis
    )
    {
        const std::size_t firstAxis =
            (axis + 1) % 3;

        const std::size_t secondAxis =
            (axis + 2) % 3;

        QPolygonF ring;

        ring.reserve(RING_SEGMENTS + 1);

        constexpr double fullTurn =
            2.0 * std::numbers::pi;

        for (int i = 0; i <= RING_SEGMENTS; ++i)
        {
            const double angle =
                fullTurn * static_cast<double>(i) /
                static_cast<double>(RING_SEGMENTS);

            const auto first = axisVector(
                firstAxis,
                RING_RADIUS * std::cos(angle)
            );

            const auto second = axisVector(
                secondAxis,
                RING_RADIUS * std::sin(angle)
            );

            const auto displacement =
                slicer::math::add(first, second);

            ring << frame.project(displacement);
        }

        QColor color = axisColor(axis);

        color.setAlpha(190);

        painter.save();

        painter.setBrush(Qt::NoBrush);

        painter.setPen(
            QPen(
                QColor(20, 20, 20, 110),
                3.5
            )
        );

        painter.drawPolyline(ring);

        painter.setPen(
            QPen(
                color,
                1.8,
                Qt::SolidLine,
                Qt::RoundCap,
                Qt::RoundJoin
            )
        );

        painter.drawPolyline(ring);

        painter.restore();
    }

    // =========================================================
    // FRAME INVALIDATION
    // =========================================================

    /**
     * @brief Clears previously displayed graphical controls.
     *
     * Avoids redundant repaint requests when already empty.
     */
    void clearFrame()
    {
        if (m_frame || m_highlightedAxis)
        {
            m_frame.reset();

            m_highlightedAxis.reset();

            update();
        }
    }

    // Cached projection of the selected object's gizmo.
    std::optional<Frame> m_frame;

    // Axis currently hovered or actively manipulated.
    std::optional<std::size_t> m_highlightedAxis;
};