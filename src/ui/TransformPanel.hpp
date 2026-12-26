#pragma once

#include <QScrollArea>
#include <QPointer>
#include <QString>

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
class TransformPanel final : public QScrollArea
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

    /** @brief Empty text clears the persistent status-bar warning. */
    Q_SIGNAL void printWarningChanged(const QString& warning);

private:
    /** @brief Commits a complete, valid set of machine dimensions. */
    void applyVolume();

    /** @brief Disables checking and removes all three dimensions. */
    void clearVolume();

    /**
     * @brief Synchronizes the volume editors with the applied
     *        session configuration.
     *
     * Called during initialization and after a successful
     * volume application or clearing operation.
     *
     * Ordinary pose and selection changes preserve pending
     * volume input.
     */
    void syncVolumeFields();

    /** @brief Rechecks the active surface independently of selection. */
    void updateVolumeWarning();

    /** @brief Parses a required finite value using either decimal separator. */
    static double readNumber(const QLineEdit& field);

    /**
     * @brief Synchronizes all fields with the selected pose.
     *
     * Disables editing when no object is selected.
     * Preserves drafts across previews and temporary deselection.
     * Refreshes unmodified fields from the latest validated pose.
     */
    void refresh();

    /** @brief Checks all six editors for uncommitted input. */
    bool hasPendingEdits() const;

    /** @brief Releases user edits before a full panel refresh. */
    void clearDraft();

    /** @brief Restores current values without changing the object. */
    void discardEdits();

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

    // Full-precision Euler branch, independent of rounded field text.
    std::optional<slicer::math::Vector3> m_referenceAngles;

    QWidget* m_controls = nullptr;

    std::array<QLineEdit*, 3> m_translation{};
    std::array<QLineEdit*, 3> m_rotation{};

    QPushButton* m_applyButton = nullptr;
    QPushButton* m_resetButton = nullptr;

    QLabel* m_status = nullptr;

    // The panel owns editable text and presentation state.
    // Applied dimensions belong to the viewport session.
    std::array<QLineEdit*, 3> m_volumeFields{};
    QLabel* m_volumeInfo = nullptr;
    QLabel* m_volumeResult = nullptr;
    QString m_lastWarning;
};