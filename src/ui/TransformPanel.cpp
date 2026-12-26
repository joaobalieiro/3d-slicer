#include "TransformPanel.hpp"
#include "Viewport.hpp"

#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QLocale>
#include <QPushButton>
#include <QString>
#include <QStringList>
#include <QVBoxLayout>
#include <QWidget>

#include <cmath>
#include <cstddef>
#include <exception>
#include <initializer_list>
#include <numbers>
#include <stdexcept>

namespace
{
    constexpr double DEGREES_TO_RADIANS =
        std::numbers::pi / 180.0;

    constexpr double RADIANS_TO_DEGREES =
        180.0 / std::numbers::pi;

    // Display precision is independent of the precision
    // retained by the mathematical transformation.
    constexpr int DISPLAY_PRECISION = 12;

    // Display-only tolerance in degrees. Never round the stored pose,
    // unedited field values or linear coordinates.
    double displayDegrees(double radians) noexcept
    {
        constexpr double zeroTolerance = 1.0e-12;
        const double degrees = radians * RADIANS_TO_DEGREES;
        return std::abs(degrees) < zeroTolerance ? 0.0 : degrees;
    }
}

// =============================================================
// PANEL INITIALIZATION
// =============================================================

TransformPanel::TransformPanel(
    Viewport& viewport,
    QWidget* parent
)
    : QScrollArea(parent),
      m_viewport(&viewport)
{
    // Preserve the panel identity independently of its
    // position within the sidebar tab collection.
    setObjectName(
        QStringLiteral("TransformPanel")
    );

    // Allow the numerical controls and placement actions
    // to remain accessible on smaller displays and under
    // high-DPI scaling.
    setWidgetResizable(true);

    // The tab container provides the surrounding frame.
    setFrameShape(QFrame::NoFrame);

    auto* content = new QWidget(this);

    auto* layout = new QVBoxLayout(content);

    layout->setContentsMargins(12, 12, 12, 12);
    layout->setSpacing(12);

    m_controls = new QWidget(content);

    auto* controlsLayout =
        new QVBoxLayout(m_controls);

    controlsLayout->setContentsMargins(0, 0, 0, 0);
    controlsLayout->setSpacing(12);

    const std::array<QString, 3> axes{
        QStringLiteral("X"),
        QStringLiteral("Y"),
        QStringLiteral("Z")
    };

    // =========================================================
    // NUMERICAL INPUT GROUPS
    // =========================================================

    const auto createGroup = [&](
        const QString& title,
        const QString& unit,
        std::array<QLineEdit*, 3>& fields
    )
    {
        auto* group = new QGroupBox(
            title,
            m_controls
        );

        auto* form = new QFormLayout(group);

        form->setFieldGrowthPolicy(
            QFormLayout::AllNonFixedFieldsGrow
        );

        form->setHorizontalSpacing(10);
        form->setVerticalSpacing(8);

        for (std::size_t i = 0; i < fields.size(); ++i)
        {
            auto* editor = new QLineEdit(group);

            editor->setAlignment(
                Qt::AlignRight | Qt::AlignVCenter
            );

            editor->setPlaceholderText(
                QStringLiteral("0")
            );

            editor->setMinimumWidth(110);

            editor->setAccessibleName(
                title + QStringLiteral(" ") + axes[i]
            );

            auto* row = new QWidget(group);

            auto* rowLayout = new QHBoxLayout(row);

            rowLayout->setContentsMargins(0, 0, 0, 0);
            rowLayout->setSpacing(8);

            auto* unitLabel = new QLabel(unit, row);

            unitLabel->setMinimumWidth(26);

            rowLayout->addWidget(editor, 1);
            rowLayout->addWidget(unitLabel);

            form->addRow(axes[i], row);

            fields[i] = editor;

            connect(
                editor,
                &QLineEdit::returnPressed,
                this,
                &TransformPanel::applyChanges
            );
        }

        controlsLayout->addWidget(group);
    };

    createGroup(
        QStringLiteral("Translation"),
        QStringLiteral("mm"),
        m_translation
    );

    createGroup(
        QStringLiteral("Rotation"),
        QStringLiteral("deg"),
        m_rotation
    );

    // =========================================================
    // TRANSFORMATION COMMANDS
    // =========================================================

    auto* buttons = new QHBoxLayout();

    m_applyButton = new QPushButton(
        QStringLiteral("Apply"),
        m_controls
    );

    m_resetButton = new QPushButton(
        QStringLiteral("Reset"),
        m_controls
    );

    m_applyButton->setToolTip(
        QStringLiteral(
            "Apply the edited transformation values."
        )
    );

    m_resetButton->setToolTip(
        QStringLiteral(
            "Restore the original imported pose."
        )
    );

    buttons->addWidget(m_applyButton);
    buttons->addWidget(m_resetButton);

    controlsLayout->addLayout(buttons);

    auto* discardButton = new QPushButton(
        QStringLiteral("Discard edits"),
        m_controls
    );
    discardButton->setObjectName(QStringLiteral("DiscardEditsButton"));
    discardButton->setToolTip(
        QStringLiteral("Reload the current pose without moving the object.")
    );
    controlsLayout->addWidget(discardButton);
    connect(
        discardButton,
        &QPushButton::clicked,
        this,
        &TransformPanel::discardEdits
    );

    // =========================================================
    // GEOMETRIC PLACEMENT CONTROLS
    // =========================================================

    auto* placementGroup = new QGroupBox(
        QStringLiteral("Placement"),
        m_controls
    );

    auto* placementLayout =
        new QVBoxLayout(placementGroup);

    placementLayout->setContentsMargins(
        10, 12, 10, 10
    );

    placementLayout->setSpacing(8);

    // Horizontal centering preserves the current height.
    auto* centerXYButton = new QPushButton(
        QStringLiteral("Center XY"),
        placementGroup
    );

    centerXYButton->setObjectName(
        QStringLiteral("CenterXYButton")
    );

    centerXYButton->setToolTip(
        QStringLiteral(
            "Center the transformed object on the XY plane "
            "while preserving its current height."
        )
    );

    centerXYButton->setAccessibleName(
        QStringLiteral(
            "Center object horizontally"
        )
    );

    // Vertical placement preserves horizontal coordinates.
    auto* dropToBedButton = new QPushButton(
        QStringLiteral("Drop to Bed"),
        placementGroup
    );

    dropToBedButton->setObjectName(
        QStringLiteral("DropToBedButton")
    );

    dropToBedButton->setToolTip(
        QStringLiteral(
            "Place the lowest point of the transformed "
            "object on the printing plane at Z = 0."
        )
    );

    dropToBedButton->setAccessibleName(
        QStringLiteral(
            "Place object on the printing plane"
        )
    );

    placementLayout->addWidget(centerXYButton);

    placementLayout->addWidget(dropToBedButton);

    controlsLayout->addWidget(placementGroup);

    layout->addWidget(m_controls);

    m_status = new QLabel(content);

    m_status->setWordWrap(true);
    m_status->setTextFormat(Qt::PlainText);

    layout->addWidget(m_status);

    // Keep machine settings available before importing or selecting a part.
    auto* volumeGroup = new QGroupBox(QStringLiteral("Print volume (mm)"), content);
    auto* volumeLayout = new QVBoxLayout(volumeGroup);
    auto* hint = new QLabel(
        QStringLiteral("Full X and Y spans centered at zero. Z starts at the bed."),
        volumeGroup
    );
    hint->setWordWrap(true);
    volumeLayout->addWidget(hint);

    auto* volumeForm = new QFormLayout();
    volumeForm->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    volumeLayout->addLayout(volumeForm);

    m_volumeInfo = new QLabel(volumeGroup);
    m_volumeInfo->setWordWrap(true);
    m_volumeInfo->setTextFormat(Qt::PlainText);
    m_volumeResult = new QLabel(volumeGroup);
    m_volumeResult->setWordWrap(true);
    m_volumeResult->setTextFormat(Qt::PlainText);
    m_volumeResult->setObjectName(QStringLiteral("PrintVolumeResult"));

    for (std::size_t i = 0; i < axes.size(); ++i)
    {
        auto* field = new QLineEdit(volumeGroup);
        field->setObjectName(QStringLiteral("PrintVolume") + axes[i]);
        field->setAccessibleName(QStringLiteral("Print volume in mm, ") + axes[i]);
        field->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
        m_volumeFields[i] = field;
        volumeForm->addRow(axes[i], field);
        connect(field, &QLineEdit::returnPressed, this, &TransformPanel::applyVolume);
        connect(field, &QLineEdit::textEdited, this, [this]()
        {
            const bool configured =
                m_viewport &&
                m_viewport->sceneState().printVolume().has_value();

            m_volumeInfo->setText(
                configured
                    ? QStringLiteral("Pending changes. Previous limits remain active.")
                    : QStringLiteral("Enter all dimensions and apply to enable checks.")
            );
        });
    }

    auto* volumeButtons = new QHBoxLayout();
    auto* applyLimits = new QPushButton(QStringLiteral("Apply limits"), volumeGroup);
    auto* clearLimits = new QPushButton(QStringLiteral("Clear limits"), volumeGroup);
    volumeButtons->addWidget(applyLimits);
    volumeButtons->addWidget(clearLimits);
    volumeLayout->addLayout(volumeButtons);
    volumeLayout->addWidget(m_volumeInfo);
    volumeLayout->addWidget(m_volumeResult);
    layout->addWidget(volumeGroup);
    connect(applyLimits, &QPushButton::clicked, this, &TransformPanel::applyVolume);
    connect(clearLimits, &QPushButton::clicked, this, &TransformPanel::clearVolume);

    connect(
        &viewport,
        &Viewport::printVolumeChanged,
        this,
        &TransformPanel::syncVolumeFields
    );

    // Read the existing session instead of resetting its limits
    // when constructing or recreating the numerical panel.
    syncVolumeFields();
    layout->addStretch();

    setWidget(content);

    // =========================================================
    // GEOMETRIC PLACEMENT ACTIONS
    // =========================================================

    /**
     * Execute placement operations through the viewport
     * without exposing mutable mesh or transformation data
     * to the numerical control panel.
     */
    const auto applyPlacement =
        [this](slicer::scene::Placement action)
    {
        if (
            !m_viewport ||
            !m_viewport->isObjectSelected()
        )
        {
            refresh();

            return;
        }

        // Prevent pending numerical edits from being
        // silently discarded by a placement operation.
        if (hasPendingEdits())
        {
            m_status->setText(
                QStringLiteral(
                    "Apply or discard pending edits "
                    "before positioning the object."
                )
            );

            return;
        }

        try
        {
            m_viewport->placeSelectedObject(action);

            // A no-op placement may not emit a transformation
            // signal. Explicitly report successful completion
            // in both changed and unchanged states.
            switch (action)
            {
                case slicer::scene::Placement::CenterXY:
                {
                    m_status->setText(
                        QStringLiteral(
                            "Object centered on the XY plane."
                        )
                    );

                    break;
                }

                case slicer::scene::Placement::DropToBed:
                {
                    m_status->setText(
                        QStringLiteral(
                            "Object placed on the printing plane."
                        )
                    );

                    break;
                }

                default:
                {
                    break;
                }
            }

            // Restore keyboard manipulation immediately
            // after completing the placement operation.
            m_viewport->setFocus(
                Qt::OtherFocusReason
            );
        }
        catch (const std::exception& error)
        {
            // The previous validated transformation remains
            // active whenever placement validation fails.
            m_status->setText(
                QStringLiteral(
                    "Placement failed: %1"
                ).arg(
                    QString::fromUtf8(error.what())
                )
            );
        }
    };

    connect(
        centerXYButton,
        &QPushButton::clicked,
        this,
        [applyPlacement]()
        {
            applyPlacement(
                slicer::scene::Placement::CenterXY
            );
        }
    );

    connect(
        dropToBedButton,
        &QPushButton::clicked,
        this,
        [applyPlacement]()
        {
            applyPlacement(
                slicer::scene::Placement::DropToBed
            );
        }
    );

    // =========================================================
    // SIGNAL CONNECTIONS
    // =========================================================

    connect(
        m_applyButton,
        &QPushButton::clicked,
        this,
        &TransformPanel::applyChanges
    );

    connect(
        m_resetButton,
        &QPushButton::clicked,
        this,
        &TransformPanel::resetPose
    );

    connect(
        &viewport,
        &Viewport::modelReplaced,
        this,
        [this]()
        {
            clearDraft();
            m_referenceAngles.reset();
        }
    );

    connect(
        &viewport,
        &Viewport::transformStateChanged,
        this,
        &TransformPanel::refresh
    );

    connect(
        &viewport,
        &QObject::destroyed,
        this,
        [this]()
        {
            m_viewport = nullptr;
            clearDraft();
            m_referenceAngles.reset();
            refresh();
        }
    );

    refresh();
}

// =============================================================
// NUMERICAL INPUT AND OUTPUT
// =============================================================

std::optional<double> TransformPanel::readField(
    const QLineEdit& field
)
{
    // Preserve unedited values directly from the mathematical
    // state instead of parsing their rounded display strings.
    if (!field.isModified())
    {
        return std::nullopt;
    }

    return readNumber(field);
}

double TransformPanel::readNumber(const QLineEdit& field)
{
    QString text = field.text().trimmed();

    // Accept both common decimal conventions.
    // Mixed decimal separators are rejected by toDouble().
    text.replace(
        QLatin1Char(','),
        QLatin1Char('.')
    );

    bool valid = false;

    const double value = text.toDouble(&valid);

    if (!valid || !std::isfinite(value))
    {
        throw std::invalid_argument(
            "Enter a valid finite numerical value."
        );
    }

    return value;
}

std::optional<double> TransformPanel::readAngle(
    const QLineEdit& field
)
{
    const auto degrees = readField(field);

    if (!degrees)
    {
        return std::nullopt;
    }

    // Reduce complete revolutions before converting
    // the angle into the mathematical core's units.
    const double reduced =
        std::remainder(*degrees, 360.0);

    return reduced * DEGREES_TO_RADIANS;
}

void TransformPanel::writeField(
    QLineEdit& field,
    double value
)
{
    // Suppress negative zero in the displayed representation.
    const double displayed =
        value == 0.0 ? 0.0 : value;

    field.setText(
        QString::number(
            displayed,
            'g',
            DISPLAY_PRECISION
        )
    );

    field.setModified(false);
}

// =============================================================
// VIEWPORT STATE SYNCHRONIZATION
// =============================================================

bool TransformPanel::hasPendingEdits() const
{
    for (std::size_t i = 0; i < m_translation.size(); ++i)
    {
        if (m_translation[i]->isModified() || m_rotation[i]->isModified())
        {
            return true;
        }
    }

    return false;
}

void TransformPanel::clearDraft()
{
    for (auto* field : m_translation)
    {
        field->setModified(false);
    }

    for (auto* field : m_rotation)
    {
        field->setModified(false);
    }
}

void TransformPanel::discardEdits()
{
    clearDraft();
    refresh();
}

void TransformPanel::refresh()
{
    // Also runs for drag previews, cancellation, undo and model replacement.
    updateVolumeWarning();
    const auto pose = m_viewport
        ? m_viewport->selectedPose()
        : std::optional<slicer::scene::Transform::Pose>{};

    m_controls->setEnabled(pose.has_value());
    const bool pending = hasPendingEdits();

    if (!pose)
    {
        // The same model may be selected again. A successful import
        // clears its predecessor's draft through modelReplaced().
        for (const auto& group : {m_translation, m_rotation})
        {
            for (auto* field : group)
            {
                if (!field->isModified())
                {
                    field->clear();
                    field->setModified(false);
                }
            }
        }

        m_status->setText(
            pending
                ? QStringLiteral("Edits retained. Reselect the object to continue.")
                : QStringLiteral("Select an object to edit its transformation.")
        );
        return;
    }

    const auto& translation = pose->translation;
    const auto angles = slicer::scene::PoseEdit::anglesForEditing(
        pose->rotation,
        m_referenceAngles
    );
    m_referenceAngles = angles;

    const auto syncField = [](QLineEdit& field, double value)
    {
        if (!field.isModified())
        {
            writeField(field, value);
        }
    };

    syncField(*m_translation[0], translation.x);
    syncField(*m_translation[1], translation.y);
    syncField(*m_translation[2], translation.z);
    syncField(*m_rotation[0], displayDegrees(angles.x));
    syncField(*m_rotation[1], displayDegrees(angles.y));
    syncField(*m_rotation[2], displayDegrees(angles.z));

    m_status->setText(
        pending
            ? QStringLiteral(
                "Pending edits retained. Apply replaces the edited values "
                "in the current pose. Discard edits reloads all fields."
            )
            : QStringLiteral("Edit the values and press Apply or Enter.")
    );
}

// =============================================================
// TRANSACTIONAL NUMERICAL EDITING
// =============================================================

void TransformPanel::applyChanges()
{
    if (!m_viewport)
    {
        refresh();
        return;
    }

    const auto current =
        m_viewport->selectedPose();

    if (!current)
    {
        refresh();
        return;
    }

    try
    {
        slicer::scene::PoseEdit edit;

        edit.translationMm.x =
            readField(*m_translation[0]);

        edit.translationMm.y =
            readField(*m_translation[1]);

        edit.translationMm.z =
            readField(*m_translation[2]);

        edit.rotationRadians.x =
            readAngle(*m_rotation[0]);

        edit.rotationRadians.y =
            readAngle(*m_rotation[1]);

        edit.rotationRadians.z =
            readAngle(*m_rotation[2]);

        // Avoid unnecessary matrix validation and
        // bounding box reconstruction for empty edits.
        if (!edit.translationMm.hasValue() &&
            !edit.rotationRadians.hasValue())
        {
            return;
        }

        // Use the same Euler branch for display and partial angle edits.
        // Keep this hint local until the viewport accepts the new pose.
        auto reference = m_referenceAngles;
        if (edit.rotationRadians.hasValue())
        {
            reference = edit.rotationRadians.merge(
                slicer::scene::PoseEdit::anglesForEditing(
                    current->rotation,
                    m_referenceAngles
                )
            );
        }

        const auto candidate = edit.applyTo(*current, m_referenceAngles);

        // The viewport validates transformation matrices,
        // world bounds, clipping and GPU representation.
        m_viewport->setObjectPose(candidate);
        m_referenceAngles = reference;
        discardEdits();

        // Restore viewport keyboard navigation after
        // successfully committing numerical changes.
        m_viewport->setFocus(
            Qt::OtherFocusReason
        );

        m_status->setText(
            QStringLiteral("Transformation applied.")
        );
    }
    catch (const std::exception& error)
    {
        // Preserve the previous validated pose.
        // Retain the pending text so the user can correct it.
        m_status->setText(
            QStringLiteral("Transformation rejected: %1")
                .arg(QString::fromUtf8(error.what()))
        );
    }
}

// =============================================================
// ORIGINAL POSE RESTORATION
// =============================================================

void TransformPanel::resetPose()
{
    if (!m_viewport || !m_viewport->isObjectSelected())
    {
        refresh();
        return;
    }

    try
    {
        if (hasPendingEdits())
        {
            m_status->setText(
                QStringLiteral("Apply or discard pending edits before Reset.")
            );
            return;
        }

        // Restore identity translation, rotation and scale
        // while preserving the original local pivot.
        m_viewport->setObjectPose(
            slicer::scene::Transform::Pose{}
        );

        m_referenceAngles.reset();
        refresh();

        // Allow immediate reversal of the reset operation.
        m_viewport->setFocus(
            Qt::OtherFocusReason
        );

        m_status->setText(
            QStringLiteral("Original pose restored.")
        );
    }
    catch (const std::exception& error)
    {
        m_status->setText(
            QStringLiteral("Reset failed: %1")
                .arg(QString::fromUtf8(error.what()))
        );
    }
}

// =============================================================
// PRINT VOLUME SETTINGS AND NON-BLOCKING WARNINGS
// =============================================================

void TransformPanel::applyVolume()
{
    if (!m_viewport)
    {
        return;
    }

    try
    {
        const slicer::math::Vector3 size{
            readNumber(*m_volumeFields[0]),
            readNumber(*m_volumeFields[1]),
            readNumber(*m_volumeFields[2])
        };

        // The session validates all dimensions before committing.
        // A successful operation synchronizes the panel through
        // the viewport's printVolumeChanged signal.
        m_viewport->applyPrintVolume(size);
    }
    catch (const std::invalid_argument&)
    {
        const bool configured =
            m_viewport->sceneState().printVolume().has_value();

        m_volumeInfo->setText(
            configured
                ? QStringLiteral("Enter three positive numbers. Previous limits remain active.")
                : QStringLiteral("Enter three positive numbers. Checks remain off.")
        );
    }
}

void TransformPanel::clearVolume()
{
    if (m_viewport)
    {
        m_viewport->clearPrintVolume();
    }
}

void TransformPanel::syncVolumeFields()
{
    if (!m_viewport)
    {
        return;
    }

    const auto& volume =
        m_viewport->sceneState().printVolume();

    if (volume)
    {
        const auto size = volume->dimensions();

        const std::array<double, 3> dimensions{
            size.x,
            size.y,
            size.z
        };

        // Preserve round-trip precision when the user reapplies
        // an unchanged configuration or edits just one dimension.
        const QLocale locale = QLocale::c();

        for (std::size_t i = 0; i < dimensions.size(); ++i)
        {
            m_volumeFields[i]->setText(
                locale.toString(
                    dimensions[i],
                    'g',
                    QLocale::FloatingPointShortest
                )
            );

            m_volumeFields[i]->setModified(false);
        }

        m_volumeInfo->setText(
            QStringLiteral("Limits applied for this session.")
        );
    }
    else
    {
        for (auto* field : m_volumeFields)
        {
            field->clear();
            field->setModified(false);
        }

        m_volumeInfo->setText(
            QStringLiteral("No limits configured.")
        );
    }

    updateVolumeWarning();
}

void TransformPanel::updateVolumeWarning()
{
    QString warning;
    QString result;

    if (m_viewport && m_viewport->sceneState().printVolume())
    {
        const auto& volume =
            *m_viewport->sceneState().printVolume();

        const auto size = volume.dimensions();

        result = QStringLiteral("Active (mm): %1 x %2 x %3")
            .arg(size.x, 0, 'g', DISPLAY_PRECISION)
            .arg(size.y, 0, 'g', DISPLAY_PRECISION)
            .arg(size.z, 0, 'g', DISPLAY_PRECISION);

        const auto bounds = m_viewport->surfaceBounds();

        if (bounds)
        {
            const auto check = volume.check(*bounds);
            if (check.inside())
            {
                result += QStringLiteral("\nInside print volume.");
            }
            else
            {
                QStringList violations;
                if (check.outsideX)
                {
                    violations << QStringLiteral("X");
                }
                if (check.outsideY)
                {
                    violations << QStringLiteral("Y");
                }
                if (check.belowBed)
                {
                    violations << QStringLiteral("below bed");
                }
                if (check.aboveTop)
                {
                    violations << QStringLiteral("above Z limit");
                }
                warning = QStringLiteral("Outside print volume: %1")
                    .arg(violations.join(QStringLiteral(", ")));
                result += QStringLiteral("\n") + warning;
            }
        }
    }

    if (result != m_volumeResult->text())
    {
        m_volumeResult->setText(result);
    }
    if (warning != m_lastWarning)
    {
        m_lastWarning = warning;
        emit printWarningChanged(warning);
    }
}