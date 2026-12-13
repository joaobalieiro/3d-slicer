#include "ModelInformationPanel.hpp"

#include "io/ImportedModel.hpp"

#include <QFormLayout>
#include <QLabel>
#include <QWidget>

namespace
{
    /**
     * @brief Creates a read-only information value label.
     *
     * @param parent Widget responsible for label ownership.
     * @return Newly created value label.
     */
    QLabel* createValueLabel(QWidget* parent)
    {
        auto* label =
            new QLabel(QStringLiteral("-"), parent);

        // Imported filenames must be displayed as
        // literal text rather than interpreted as HTML.
        label->setTextFormat(Qt::PlainText);

        // Allow users to copy filenames and numerical values.
        label->setTextInteractionFlags(
            Qt::TextSelectableByMouse
        );

        // Permit long filenames to occupy multiple lines
        // instead of unnecessarily expanding the panel.
        label->setWordWrap(true);

        return label;
    }

    /**
     * @brief Formats a geometric length in millimeters.
     *
     * @param value Length expressed in millimeters.
     * @return Formatted numerical value with its unit.
     */
    QString formatLength(double value)
    {
        // General notation preserves small nonzero
        // dimensions without forcing fixed decimal places.
        // Scientific notation may be used for extreme values.
        return QStringLiteral("%1 mm").arg(
            QString::number(value, 'g', 10)
        );
    }
}

// =============================================================
// PANEL INITIALIZATION
// =============================================================

ModelInformationPanel::ModelInformationPanel(
    QWidget* parent
)
    : QDockWidget(
        QStringLiteral("Model Information"),
        parent
    )
{
    // Provide a stable identifier for future window
    // layout persistence and graphical integration tests.
    setObjectName(
        QStringLiteral("ModelInformationPanel")
    );

    // Keep the information panel docked on either
    // side of the central rendering viewport.
    setAllowedAreas(
        Qt::LeftDockWidgetArea |
        Qt::RightDockWidgetArea
    );

    // Allow repositioning without closing the panel
    // or detaching it into a separate window.
    setFeatures(
        QDockWidget::DockWidgetMovable
    );

    auto* content = new QWidget(this);

    content->setMinimumWidth(230);

    auto* layout = new QFormLayout(content);

    layout->setContentsMargins(
        12, 12, 12, 12
    );

    layout->setHorizontalSpacing(12);

    layout->setVerticalSpacing(10);

    layout->setFormAlignment(
        Qt::AlignTop | Qt::AlignLeft
    );

    layout->setLabelAlignment(
        Qt::AlignLeft | Qt::AlignTop
    );

    layout->setFieldGrowthPolicy(
        QFormLayout::AllNonFixedFieldsGrow
    );

    // Wrap fields below their labels when the
    // available horizontal space becomes insufficient.
    layout->setRowWrapPolicy(
        QFormLayout::WrapLongRows
    );

    // =========================================================
    // MODEL INFORMATION FIELDS
    // =========================================================

    m_fileLabel =
        createValueLabel(content);

    m_formatLabel =
        createValueLabel(content);

    m_vertexCountLabel =
        createValueLabel(content);

    m_triangleCountLabel =
        createValueLabel(content);

    m_widthLabel =
        createValueLabel(content);

    m_depthLabel =
        createValueLabel(content);

    m_heightLabel =
        createValueLabel(content);

    layout->addRow(
        QStringLiteral("File:"),
        m_fileLabel
    );

    layout->addRow(
        QStringLiteral("Format:"),
        m_formatLabel
    );

    layout->addRow(
        QStringLiteral("Vertices:"),
        m_vertexCountLabel
    );

    layout->addRow(
        QStringLiteral("Triangles:"),
        m_triangleCountLabel
    );

    layout->addRow(
        QStringLiteral("Width (X):"),
        m_widthLabel
    );

    layout->addRow(
        QStringLiteral("Depth (Y):"),
        m_depthLabel
    );

    layout->addRow(
        QStringLiteral("Height (Z):"),
        m_heightLabel
    );

    // Install the content widget only after its
    // layout and child widgets have been configured.
    setWidget(content);

    // The application starts without an imported model.
    setModel(nullptr);
}

// =============================================================
// MESH FORMAT REPRESENTATION
// =============================================================

QString ModelInformationPanel::formatName(
    slicer::io::MeshFormat format
)
{
    using slicer::io::MeshFormat;

    switch (format)
    {
        case MeshFormat::StlAscii:
            return QStringLiteral("ASCII STL");

        case MeshFormat::StlBinary:
            return QStringLiteral("Binary STL");

        case MeshFormat::Obj:
            return QStringLiteral("Wavefront OBJ");

        case MeshFormat::Unknown:
            return QStringLiteral("Unknown format");
    }

    return QStringLiteral("Unknown format");
}

// =============================================================
// MODEL INFORMATION UPDATE
// =============================================================

void ModelInformationPanel::setModel(
    const slicer::io::ImportedModel* model
)
{
    if (!model)
    {
        // Distinguish an empty scene from an imported
        // model containing valid zero-valued dimensions.
        m_fileLabel->setText(
            QStringLiteral("No model loaded")
        );

        const QString emptyValue =
            QStringLiteral("-");

        m_formatLabel->setText(emptyValue);

        m_vertexCountLabel->setText(emptyValue);

        m_triangleCountLabel->setText(emptyValue);

        m_widthLabel->setText(emptyValue);

        m_depthLabel->setText(emptyValue);

        m_heightLabel->setText(emptyValue);

        return;
    }

    const auto& imported =
        model->imported;

    const auto& dimensions =
        model->dimensions;

    // Preserve Unicode characters when converting the
    // native filesystem filename to a Qt display string.
    const QString fileName =
        QString::fromStdU16String(
            model->sourcePath.filename().u16string()
        );

    m_fileLabel->setText(fileName);

    // Display the detected format rather than inferring
    // it from the filename extension.
    m_formatLabel->setText(
        formatName(imported.format)
    );

    // Report counts from the original indexed mesh,
    // not the expanded graphical vertex buffer.
    m_vertexCountLabel->setText(
        QString::number(
            static_cast<qulonglong>(
                imported.mesh.vertexCount()
            )
        )
    );

    m_triangleCountLabel->setText(
        QString::number(
            static_cast<qulonglong>(
                imported.mesh.faceCount()
            )
        )
    );

    // Use cached geometric dimensions. No additional
    // traversal of the original vertex container is needed.
    m_widthLabel->setText(
        formatLength(dimensions.x)
    );

    m_depthLabel->setText(
        formatLength(dimensions.y)
    );

    m_heightLabel->setText(
        formatLength(dimensions.z)
    );
}