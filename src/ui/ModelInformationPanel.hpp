#pragma once

#include <QDockWidget>
#include <QString>

class QLabel;

namespace slicer::io
{
    struct ImportedModel;
    enum class MeshFormat;
}

/**
 * @brief Displays geometric information about the active model.
 *
 * Presents the source filename, detected file format,
 * vertex count, triangle count and Cartesian dimensions.
 *
 * Reads previously calculated geometric metadata without
 * copying mesh buffers or executing geometric algorithms.
 *
 * Does not own the imported model or retain a pointer
 * to its underlying geometry.
 *
 * All interface operations must occur on the GUI thread.
 */
class ModelInformationPanel : public QDockWidget
{
public:
    /**
     * @brief Constructs an initially empty information panel.
     *
     * @param parent Optional parent widget responsible
     *        for ownership.
     */
    explicit ModelInformationPanel(
        QWidget* parent = nullptr
    );

    /**
     * @brief Updates the displayed model information.
     *
     * @param model Read-only pointer to the active imported
     *        model, or nullptr to clear the displayed values.
     *
     * Reads cached geometric properties and import metadata.
     *
     * Does not modify the model, retain its address or
     * recalculate its bounding box.
     *
     * A non-null pointer must remain valid throughout
     * this function call.
     */
    void setModel(
        const slicer::io::ImportedModel* model
    );

    /**
     * @brief Converts an imported mesh format to a display name.
     *
     * @param format Actual format detected by the mesh loader.
     * @return Human-readable English format name.
     *
     * Provides a shared representation for the information
     * panel and application logging.
     */
    static QString formatName(
        slicer::io::MeshFormat format
    );

private:
    // Value labels are owned by the panel's content widget
    // through the Qt parent-child ownership hierarchy.
    QLabel* m_fileLabel = nullptr;

    QLabel* m_formatLabel = nullptr;

    QLabel* m_vertexCountLabel = nullptr;

    QLabel* m_triangleCountLabel = nullptr;

    QLabel* m_widthLabel = nullptr;

    QLabel* m_depthLabel = nullptr;

    QLabel* m_heightLabel = nullptr;
};