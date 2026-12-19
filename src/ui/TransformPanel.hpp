#pragma once

#include <QDockWidget>
#include <QPointer>

#include <array>
#include <optional>

#include "scene/PoseEdit.hpp"

class QLabel;
class QLineEdit;
class QPushButton;
class QWidget;
class Viewport;

/**
 * @brief Provides numerical controls for object transformations.
 *
 * Translation components are displayed in millimeters.
 * Rotation components are displayed in degrees.
 *
 * The mathematical core retains double precision and
 * represents angular quantities in radians.
 *
 * Only explicitly edited components are submitted.
 *
 * The panel does not own the active object, mesh,
 * transformation matrices or camera.
 *
 * The selected pose remains authoritative in the viewport.
 */
class TransformPanel final : public QDockWidget
{
    Q_OBJECT

public:
    /**
     * @brief Constructs the transformation control panel.
     *
     * @param viewport Viewport providing the selected object
     *        and transactional transformation interface.
     * @param parent Optional owning graphical widget.
     */
    explicit TransformPanel(
        Viewport& viewport,
        QWidget* parent = nullptr
    );

private:
    /**
     * @brief Synchronizes all fields with the selected pose.
     *
     * Disables editing when no object is selected.
     * Clears pending edits after successful state changes.
     */
    void refresh();

    /**
     * @brief Applies all modified fields in a single transaction.
     *
     * Parsing and mathematical validation failures preserve
     * the previous validated object pose.
     */
    void applyChanges();

    /**
     * @brief Restores the original object transformation.
     *
     * Preserves the imported geometry and local pivot.
     */
    void resetPose();

    /**
     * @brief Reads an explicitly modified numerical field.
     *
     * @param field Input editor.
     *
     * @return Finite numerical value or std::nullopt
     *         when the field has not been modified.
     *
     * Accepts decimal points and decimal commas.
     * Thousands separators are unsupported.
     *
     * @throws std::invalid_argument if the supplied text
     *         does not represent a finite number.
     */
    static std::optional<double> readField(
        const QLineEdit& field
    );

    /**
     * @brief Converts an edited angle from degrees to radians.
     *
     * @param field Rotation input editor.
     * @return Angle in radians or std::nullopt.
     *
     * Equivalent complete revolutions are removed before
     * conversion to avoid unnecessarily large arguments.
     */
    static std::optional<double> readAngle(
        const QLineEdit& field
    );

    /**
     * @brief Updates a field from the validated mathematical state.
     *
     * @param field Destination editor.
     * @param value Finite value in the corresponding display units.
     */
    static void writeField(
        QLineEdit& field,
        double value
    );

    // Guarded, non-owning access to the viewport.
    QPointer<Viewport> m_viewport;

    QWidget* m_controls = nullptr;

    std::array<QLineEdit*, 3> m_translation{};
    std::array<QLineEdit*, 3> m_rotation{};

    QPushButton* m_applyButton = nullptr;
    QPushButton* m_resetButton = nullptr;

    QLabel* m_status = nullptr;
};