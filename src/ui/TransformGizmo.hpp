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
     * @brief Projection parameters for a constrained
     *        world-axis rotation.
     *
     * Captures the inverse projected basis at mouse press.
     * Subsequent angular measurements remain independent
     * of changes to the selected object's orientation.
     *
     * Angular quantities are expressed in radians.
     */
    struct RotationDrag
    {
        // World rotation axis: X = 0, Y = 1, Z = 2.
        std::size_t axis = 0;

        // Projected transformation pivot.
        QPointF origin;

        // Rows of the inverse projected rotation basis.
        QPointF cosineRow;
        QPointF sineRow;

        // Initial angular coordinate of the cursor.
        double initialAngle = 0.0;

        // Continuous angular displacement from mouse press.
        double accumulatedAngle = 0.0;

        // Previous cursor sample in logical viewport coordinates.
        QPointF lastPosition;

        /**
         * @brief Detects cursor trajectories passing through
         *        the unstable center of a rotation ring.
         *
         * @param next Candidate cursor position.
         *
         * @return True when the cursor trajectory intersects
         *         the protected region around the pivot.
         *
         * Evaluates the complete segment between consecutive
         * cursor samples. This also detects fast movements
         * that would otherwise skip the central region.
         *
         * Rejecting these trajectories prevents abrupt
         * angular changes close to half a revolution.
         *
         * Time complexity: O(1).
         * Auxiliary space complexity: O(1).
         */
        [[nodiscard]]
        bool crossesPivot(
            const QPointF& next
        ) const noexcept
        {
            const QPointF step =
                next - lastPosition;

            const QPointF offset =
                origin - lastPosition;

            const double length2 =
                QPointF::dotProduct(
                    step,
                    step
                );

            if (!std::isfinite(length2))
            {
                return true;
            }

            // Project the pivot onto the cursor segment.
            // Clamp the parameter to the sampled interval.
            const double t = length2 > 0.0
                ? std::clamp(
                    QPointF::dotProduct(
                        offset,
                        step
                    ) / length2,
                    0.0,
                    1.0
                )
                : 0.0;

            const QPointF nearest =
                offset - step * t;

            const double distance2 =
                QPointF::dotProduct(
                    nearest,
                    nearest
                );

            return
                !std::isfinite(distance2) ||
                distance2 <=
                    MIN_ROTATION_RADIUS *
                    MIN_ROTATION_RADIUS;
        }

        /**
         * @brief Reconstructs the angular coordinate of
         *        a cursor position in the rotation plane.
         *
         * @param position Cursor position in logical pixels.
         *
         * @return Signed angle in radians or std::nullopt
         *         for invalid or unstable coordinates.
         *
         * The common perspective scale cancels during
         * angular reconstruction.
         *
         * Time complexity: O(1).
         * Auxiliary space complexity: O(1).
         */
        [[nodiscard]]
        std::optional<double> angleAt(
            const QPointF& position
        ) const noexcept
        {
            const QPointF relative =
                position - origin;

            const double radius =
                std::hypot(
                    relative.x(),
                    relative.y()
                );

            if (
                !std::isfinite(radius) ||
                radius < MIN_ROTATION_RADIUS
            )
            {
                return std::nullopt;
            }

            const double x =
                QPointF::dotProduct(
                    relative,
                    cosineRow
                );

            const double y =
                QPointF::dotProduct(
                    relative,
                    sineRow
                );

            if (
                !std::isfinite(x) ||
                !std::isfinite(y) ||
                (x == 0.0 && y == 0.0)
            )
            {
                return std::nullopt;
            }

            return std::atan2(y, x);
        }

        /**
         * @brief Computes continuous angular displacement.
         *
         * @param position Current cursor position.
         *
         * @return Continuous signed displacement in radians.
         *
         * Selects the equivalent angular branch closest to
         * the previously accepted displacement, preventing
         * discontinuities across the atan2 branch cut.
         *
         * Consecutive cursor samples must represent less
         * than half a revolution.
         */
        [[nodiscard]]
        std::optional<double> displacementRadians(
            const QPointF& position
        ) const noexcept
        {
            const auto angle = angleAt(position);

            if (!angle)
            {
                return std::nullopt;
            }

            constexpr double fullTurn =
                2.0 * std::numbers::pi;

            const double raw =
                *angle - initialAngle;

            const double revolutions = std::round(
                (accumulatedAngle - raw) / fullTurn
            );

            const double continuous =
                raw + revolutions * fullTurn;

            if (!std::isfinite(continuous))
            {
                return std::nullopt;
            }

            return continuous;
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

            // Prepare all projected interaction data before
            // replacing the currently displayed frame.
            std::array<ProjectedRing, 3> rings;

            for (
                std::size_t axis = 0;
                axis < rings.size();
                ++axis
            )
            {
                rings[axis].points =
                    projectRotationRing(
                        candidate,
                        axis
                    );

                rings[axis].interaction =
                    makeRotationBasis(
                        candidate,
                        axis
                    );
            }

            m_rings.swap(rings);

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

    // =========================================================
    // ROTATION RING PICKING
    // =========================================================

    /**
     * @brief Finds the closest interactive rotation ring.
     *
     * @param position Cursor position in logical pixels.
     *
     * @return Initialized rotation state or std::nullopt.
     *
     * Measures the shortest screen-space distance between
     * the cursor and each projected polygon segment.
     *
     * Uses cached ring geometry without rebuilding the
     * underlying perspective projection.
     *
     * Time complexity: O(N).
     * Auxiliary space complexity: O(1).
     */
    [[nodiscard]]
    std::optional<RotationDrag> pickRotationRing(
        const QPointF& position
    ) const
    {
        if (!m_frame)
        {
            return std::nullopt;
        }

        const QPointF relative =
            position - m_frame->origin();

        // Preserve the central pivot for planar dragging.
        if (
            std::hypot(
                relative.x(),
                relative.y()
            ) < PIVOT_EXCLUSION_RADIUS
        )
        {
            return std::nullopt;
        }

        double bestSquaredDistance =
            RING_PICK_RADIUS * RING_PICK_RADIUS;

        std::optional<RotationDrag> result;

        for (const auto& ring : m_rings)
        {
            if (
                !ring.interaction ||
                ring.points.size() < 2
            )
            {
                continue;
            }

            for (
                qsizetype i = 1;
                i < ring.points.size();
                ++i
            )
            {
                const auto& a = ring.points.at(i - 1);

                const auto& b = ring.points.at(i);

                const QPointF segment = b - a;

                const double squaredLength =
                    QPointF::dotProduct(
                        segment,
                        segment
                    );

                if (
                    !std::isfinite(squaredLength) ||
                    squaredLength <= 1.0e-12
                )
                {
                    continue;
                }

                const double parameter =
                    std::clamp(
                        QPointF::dotProduct(
                            position - a,
                            segment
                        ) / squaredLength,
                        0.0,
                        1.0
                    );

                const QPointF closest =
                    a + segment * parameter;

                const QPointF difference =
                    position - closest;

                const double squaredDistance =
                    QPointF::dotProduct(
                        difference,
                        difference
                    );

                if (
                    !std::isfinite(squaredDistance) ||
                    squaredDistance >= bestSquaredDistance
                )
                {
                    continue;
                }

                const auto initialAngle =
                    ring.interaction->angleAt(
                        position
                    );

                if (!initialAngle)
                {
                    continue;
                }

                auto candidate = *ring.interaction;

                candidate.initialAngle = *initialAngle;

                candidate.accumulatedAngle = 0.0;

                // Initialize trajectory validation from
                // the original mouse press position.
                candidate.lastPosition = position;

                result = candidate;

                bestSquaredDistance = squaredDistance;
            }
        }

        return result;
    }

    /**
     * @brief Updates graphical manipulation feedback.
     *
     * @param axis Highlighted world axis or std::nullopt.
     * @param rotation True for rotation rings and false
     *        for translation arrows.
     *
     * Translation and rotation highlights are mutually
     * exclusive, including controls on the same axis.
     */
    void setHighlightedAxis(
        std::optional<std::size_t> axis,
        bool rotation = false
    )
    {
        const bool ring =
            axis.has_value() && rotation;

        if (
            m_highlightedAxis == axis &&
            m_ringHighlighted == ring
        )
        {
            return;
        }

        m_highlightedAxis = axis;

        m_ringHighlighted = ring;

        update();
    }

    /**
     * @brief Updates hover feedback from cursor coordinates.
     *
     * @param position Cursor position in logical pixels.
     */
    void updateHover(const QPointF& position)
    {
        // Translation arrows take priority at graphical
        // intersections with rotation rings.
        const auto translation =
            pickTranslationAxis(position);

        if (translation)
        {
            setHighlightedAxis(
                translation->axis,
                false
            );

            return;
        }

        const auto rotation =
            pickRotationRing(position);

        if (rotation)
        {
            setHighlightedAxis(
                rotation->axis,
                true
            );

            return;
        }

        setHighlightedAxis(std::nullopt);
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

    // Maximum distance from the projected rotation ring
    // for cursor picking, expressed in logical pixels.
    static constexpr double RING_PICK_RADIUS = 6.0;

    // Reject nearly edge-on ring projections to avoid
    // poorly conditioned angular reconstruction.
    static constexpr double MIN_RING_DETERMINANT = 0.10;

    // Angular coordinates become unreliable close to
    // the projected rotation center.
    static constexpr double MIN_ROTATION_RADIUS = 3.0;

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
            !m_ringHighlighted &&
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
    // ROTATION PLANE PROJECTION
    // =========================================================

    /**
     * @brief Constructs the inverse screen-space basis
     *        of a world-aligned rotation plane.
     *
     * @param frame Current perspective projection.
     * @param axis Rotation axis index.
     *
     * @return Stable rotation parameters or std::nullopt
     *         for a nearly singular projection.
     *
     * Axis pairs follow the right-hand convention:
     * X -> YZ, Y -> ZX, Z -> XY.
     */
    [[nodiscard]]
    static std::optional<RotationDrag>
    makeRotationBasis(
        const Frame& frame,
        std::size_t axis
    )
    {
        const std::size_t firstAxis =
            (axis + 1) % 3;

        const std::size_t secondAxis =
            (axis + 2) % 3;

        const auto first =
            slicer::math::transformDirection(
                frame.view,
                axisVector(firstAxis, 1.0)
            );

        const auto second =
            slicer::math::transformDirection(
                frame.view,
                axisVector(secondAxis, 1.0)
            );

        // Account for perspective variation when the
        // transformation pivot is away from the screen center.
        const double offsetX =
            frame.offset.x() / frame.focal;

        const double offsetY =
            frame.offset.y() / frame.focal;

        const QPointF u(
            first.x + offsetX * first.z,
            -first.y + offsetY * first.z
        );

        const QPointF v(
            second.x + offsetX * second.z,
            -second.y + offsetY * second.z
        );

        // Determinant of the projected plane basis.
        const double determinant =
            u.x() * v.y() -
            u.y() * v.x();

        if (
            !std::isfinite(determinant) ||
            std::abs(determinant) <
                MIN_RING_DETERMINANT
        )
        {
            return std::nullopt;
        }

        RotationDrag result;

        result.axis = axis;

        result.origin = frame.origin();

        // Inverse of the 2x2 projected basis matrix.
        result.cosineRow = QPointF(
            v.y() / determinant,
            -v.x() / determinant
        );

        result.sineRow = QPointF(
            -u.y() / determinant,
            u.x() / determinant
        );

        return result;
    }

    // =========================================================
    // ROTATION RINGS
    // =========================================================

    /**
     * @brief Builds the projected polygon of a rotation ring.
     *
     * @param frame Current camera projection.
     * @param axis World rotation axis.
     *
     * @return Closed polygon in viewport coordinates.
     *
     * The resulting geometry is shared by graphical
     * rendering and cursor hit testing.
     *
     * Time complexity: O(N).
     * Auxiliary space complexity: O(N).
     * N represents the configured ring segment count.
     */
    [[nodiscard]]
    static QPolygonF projectRotationRing(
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

        return ring;
    }

    /**
     * @brief Draws a cached rotation ring.
     *
     * @param painter Active overlay painter.
     * @param axis World rotation axis.
     *
     * Nearly edge-on rings remain visible with reduced
     * opacity but cannot initiate unstable rotations.
     */
    void drawRotationRing(
        QPainter& painter,
        std::size_t axis
    ) const
    {
        const auto& ring = m_rings.at(axis);

        if (ring.points.isEmpty())
        {
            return;
        }

        const bool enabled =
            ring.interaction.has_value();

        const bool highlighted =
            enabled &&
            m_ringHighlighted &&
            m_highlightedAxis == axis;

        QColor color = highlighted
            ? QColor(255, 220, 45)
            : axisColor(axis);

        if (!enabled)
        {
            color.setAlpha(75);
        }
        else if (!highlighted)
        {
            color.setAlpha(190);
        }

        painter.save();

        painter.setBrush(Qt::NoBrush);

        painter.setPen(
            QPen(
                QColor(20, 20, 20, enabled ? 110 : 45),
                highlighted ? 6.0 : 3.5
            )
        );

        painter.drawPolyline(ring.points);

        painter.setPen(
            QPen(
                color,
                highlighted ? 4.0 : 1.8,
                Qt::SolidLine,
                Qt::RoundCap,
                Qt::RoundJoin
            )
        );

        painter.drawPolyline(ring.points);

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

            m_ringHighlighted = false;

            for (auto& ring : m_rings)
            {
                ring.points.clear();

                ring.interaction.reset();
            }

            update();
        }
    }

    /**
     * @brief Cached graphical and interaction data
     *        for one rotation ring.
     *
     * Rendering and picking share the same projected
     * polygon to prevent geometric inconsistencies.
     */
    struct ProjectedRing
    {
        QPolygonF points;

        // An empty interaction indicates a nearly
        // edge-on or otherwise unstable projection.
        std::optional<RotationDrag> interaction;
    };

    // Cached projection of the selected object's gizmo.
    std::optional<Frame> m_frame;

    // Rebuilt only when the projected frame changes.
    std::array<ProjectedRing, 3> m_rings;

    // Distinguishes rotation feedback from translation
    // feedback when both controls share the same axis.
    bool m_ringHighlighted = false;

    // Axis currently hovered or actively manipulated.
    std::optional<std::size_t> m_highlightedAxis;
};