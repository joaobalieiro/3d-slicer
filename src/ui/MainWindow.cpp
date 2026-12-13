#include "MainWindow.hpp"
#include "Viewport.hpp"
#include "ModelInformationPanel.hpp"

#include "io/ImportedModel.hpp"

#include <QAction>
#include <QDebug>
#include <QFileDialog>
#include <QFileInfo>
#include <QKeySequence>
#include <QMenu>
#include <QMenuBar>
#include <QMessageBox>
#include <QStatusBar>
#include <QString>

#include <exception>
#include <filesystem>
#include <memory>
#include <utility>

// =============================================================
// MAIN WINDOW INITIALIZATION
// =============================================================

MainWindow::MainWindow(QWidget* parent)
    : QMainWindow(parent)
{
    setWindowTitle("3D Slicer");

    resize(1280, 720);

    setMinimumSize(800, 600);

    // Qt manages the viewport lifetime through its
    // parent-child ownership hierarchy.
    m_viewport = new Viewport(this);

    setCentralWidget(m_viewport);

    // Keep model information in an independent dock
    // without changing the central viewport hierarchy.
    m_modelInformationPanel =
        new ModelInformationPanel(this);

    addDockWidget(
        Qt::RightDockWidgetArea,
        m_modelInformationPanel
    );

    initializeMenus();

    statusBar()->showMessage(
        QStringLiteral("Ready")
    );
}

// =============================================================
// APPLICATION MENU
// =============================================================

void MainWindow::initializeMenus()
{
    QMenu* fileMenu =
        menuBar()->addMenu(
            QStringLiteral("&File")
        );

    QAction* openAction =
        fileMenu->addAction(
            QStringLiteral("&Open Model...")
        );

    // Use the standard platform-specific shortcut
    // for opening files, typically Ctrl+O.
    openAction->setShortcut(
        QKeySequence(QKeySequence::Open)
    );

    openAction->setStatusTip(
        QStringLiteral(
            "Open an STL or OBJ mesh file."
        )
    );

    connect(
        openAction,
        &QAction::triggered,
        this,
        &MainWindow::openModel
    );

    fileMenu->addSeparator();

    QAction* exitAction =
        fileMenu->addAction(
            QStringLiteral("E&xit")
        );

    exitAction->setShortcut(
        QKeySequence(
            QStringLiteral("Ctrl+Q")
        )
    );

    exitAction->setStatusTip(
        QStringLiteral(
            "Close the application."
        )
    );

    connect(
        exitAction,
        &QAction::triggered,
        this,
        &QWidget::close
    );
}

// =============================================================
// MODEL FILE SELECTION AND IMPORT
// =============================================================

void MainWindow::openModel()
{
    const QString selectedPath =
        QFileDialog::getOpenFileName(
            this,
            QStringLiteral("Open Model"),
            QString(),
            QStringLiteral(
                "3D Models (*.stl *.obj *.STL *.OBJ);;"
                "STL Files (*.stl *.STL);;"
                "OBJ Files (*.obj *.OBJ);;"
                "All Files (*)"
            )
        );

    // Canceling the selection must preserve both the
    // current model and the current camera state.
    if (selectedPath.isEmpty())
    {
        return;
    }

    try
    {
        // Preserve Unicode filenames through UTF-16
        // filesystem path construction.
        const std::filesystem::path path{
            selectedPath.toStdU16String()
        };

        // Parse and analyze the new model before
        // accessing or modifying graphical resources.
        auto candidate =
            std::make_unique<slicer::io::ImportedModel>(
                slicer::io::loadImportedModel(path)
            );

        // Transfer ownership to the viewport.
        // The previous scene remains unchanged if
        // graphical candidate preparation fails.
        m_viewport->replaceModel(
            std::move(candidate)
        );

        // Access the committed model through the
        // viewport's read-only interface.
        //
        // The local candidate pointer has transferred
        // its ownership and must no longer be dereferenced.
        const auto& model =
            *m_viewport->activeModel();

        const auto& imported =
            model.imported;

        const auto& dimensions =
            model.dimensions;

        // Refresh the information panel only after
        // successful transactional model replacement.
        //
        // The panel reads the committed model without
        // retaining ownership or a persistent pointer.
        m_modelInformationPanel->setModel(&model);

        // Reflect the currently displayed model in
        // the main window title.
        setWindowTitle(
            QStringLiteral("3D Slicer - %1").arg(
                QFileInfo(selectedPath).fileName()
            )
        );

        // Report success only after CPU import and
        // graphical replacement have both completed.
        qInfo()
            << "Model loaded successfully:";

        qInfo().noquote()
            << "Source file:"
            << selectedPath;

        qInfo().noquote()
            << "Detected format:"
            << ModelInformationPanel::formatName(
                imported.format
            );

        qInfo()
            << "Vertex count:"
            << static_cast<qulonglong>(
                imported.mesh.vertexCount()
            );

        qInfo()
            << "Triangle count:"
            << static_cast<qulonglong>(
                imported.mesh.faceCount()
            );

        qInfo()
            << "Source face count:"
            << static_cast<qulonglong>(
                imported.sourceFaceCount
            );

        qInfo()
            << "Triangulated polygon count:"
            << static_cast<qulonglong>(
                imported.triangulatedPolygonCount
            );

        qInfo()
            << "Nonzero STL attribute count:"
            << static_cast<qulonglong>(
                imported.nonZeroAttributeCount
            );

        qInfo()
            << "Model dimensions (mm):"
            << dimensions.x
            << dimensions.y
            << dimensions.z;

        qInfo()
            << "Bounding box minimum (mm):"
            << model.bounds.minimum.x
            << model.bounds.minimum.y
            << model.bounds.minimum.z;

        qInfo()
            << "Bounding box maximum (mm):"
            << model.bounds.maximum.x
            << model.bounds.maximum.y
            << model.bounds.maximum.z;

        statusBar()->showMessage(
            QStringLiteral(
                "Model loaded successfully."
            )
        );

        // Return keyboard focus to the viewport so
        // camera commands are immediately available.
        m_viewport->setFocus(
            Qt::OtherFocusReason
        );
    }
    catch (const std::exception& error)
    {
        qWarning().noquote()
            << "Model import failed:"
            << QString::fromUtf8(error.what());

        statusBar()->showMessage(
            QStringLiteral(
                "Model import failed."
            )
        );

        QMessageBox::critical(
            this,
            QStringLiteral("Import Error"),
            QStringLiteral(
                "Unable to load the selected model.\n\n%1"
            ).arg(
                QString::fromUtf8(error.what())
            )
        );
    }
}