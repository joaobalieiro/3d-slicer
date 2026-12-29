#include "MainWindow.hpp"
#include "Viewport.hpp"
#include "ModelInformationPanel.hpp"
#include "TransformPanel.hpp"
#include "SupportPanel.hpp"

#include "io/ImportedModel.hpp"

#include <QAction>
#include <QCloseEvent>
#include <QDebug>
#include <QProgressBar>
#include <QPushButton>
#include <QFileDialog>
#include <QFileInfo>
#include <QKeySequence>
#include <QLabel>
#include <QMenu>
#include <QMenuBar>
#include <QMessageBox>
#include <QSplitter>
#include <QStatusBar>
#include <QString>
#include <QTabWidget>
#include <QTimer>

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

    // =========================================================
    // CENTRAL WORKSPACE
    // =========================================================

    // The horizontal splitter provides a permanent viewport
    // and sidebar arrangement while allowing users to adjust
    // their relative widths.
    //
    // Neither component can be detached, repositioned
    // or collapsed through ordinary interface interaction.
    auto* workspace = new QSplitter(
        Qt::Horizontal,
        this
    );

    workspace->setObjectName(
        QStringLiteral("WorkspaceSplitter")
    );

    workspace->setChildrenCollapsible(false);

    workspace->setHandleWidth(5);

    // =========================================================
    // OPENGL VIEWPORT
    // =========================================================

    // Establish the final widget ownership hierarchy before
    // OpenGL initialization to avoid unnecessary reparenting
    // of an initialized graphical viewport.
    m_viewport = new Viewport(workspace);

    // Preserve a usable rendering area independently of
    // the sidebar width selected by the user.
    m_viewport->setMinimumWidth(320);

    // =========================================================
    // FIXED TOOL SIDEBAR
    // =========================================================

    auto* tabs = new QTabWidget(workspace);

    tabs->setObjectName(
        QStringLiteral("ObjectSidebar")
    );

    // Reserve sufficient space for numerical editors,
    // measurement units and placement controls.
    tabs->setMinimumWidth(270);

    // Tool pages have a stable order and cannot be
    // individually removed by the user.
    tabs->setMovable(false);

    tabs->setTabsClosable(false);

    // Preserve access to additional tool pages when
    // their combined labels exceed the sidebar width.
    tabs->setUsesScrollButtons(true);

    // =========================================================
    // MODEL INFORMATION TAB
    // =========================================================

    m_modelInformationPanel =
        new ModelInformationPanel(tabs,m_viewport);

    tabs->addTab(
        m_modelInformationPanel,
        QStringLiteral("Information")
    );

    // =========================================================
    // OBJECT TRANSFORMATION TAB
    // =========================================================

    auto* transformPanel = new TransformPanel(
        *m_viewport,
        tabs
    );

    tabs->addTab(
        transformPanel,
        QStringLiteral("Transformations")
    );

    auto* supportPanel = new SupportPanel(
        *m_viewport,
        tabs
    );

    tabs->addTab(
        supportPanel,
        QStringLiteral("Supports")
    );

    connect(
        m_viewport,
        &Viewport::supportPicked,
        tabs,
        [tabs, supportPanel]()
        {
            tabs->setCurrentWidget(supportPanel);
        }
    );

    // =========================================================
    // INITIAL TAB SELECTION
    // =========================================================

    // Create each tool page exactly once.
    //
    // Switching between tabs preserves numerical editor
    // state, signal connections and object references.
    tabs->setCurrentWidget(
        m_modelInformationPanel
    );

    // =========================================================
    // WORKSPACE LAYOUT
    // =========================================================

    workspace->addWidget(m_viewport);

    workspace->addWidget(tabs);

    // Allocate additional horizontal space to the viewport
    // when the application window is enlarged.
    //
    // Preserve the sidebar width selected by the user
    // whenever the available space permits it.
    workspace->setStretchFactor(0, 1);

    workspace->setStretchFactor(1, 0);

    // Initial window dimensions:
    //
    // Viewport:       955 logical pixels.
    // Splitter:         5 logical pixels.
    // Sidebar:        320 logical pixels.
    // Total width:   1280 logical pixels.
    workspace->setSizes({
        955,
        320
    });

    // Transfer workspace ownership to the main window.
    // The Qt parent-child hierarchy manages all tool pages.
    setCentralWidget(workspace);

    initializeMenus();

    // A busy indicator avoids inventing percentages for files of unknown cost.
    m_importProgress = new QProgressBar(statusBar());
    m_importProgress->setObjectName(QStringLiteral("ImportProgress"));
    m_importProgress->setRange(0, 0);
    m_importProgress->setMaximumWidth(96);
    m_importProgress->setAccessibleName(QStringLiteral("Loading model"));
    m_importProgress->setTextVisible(false);
    m_cancelImport = new QPushButton(QStringLiteral("Cancel import"), statusBar());
    m_cancelImport->setObjectName(QStringLiteral("CancelImportButton"));
    statusBar()->addPermanentWidget(m_importProgress);
    statusBar()->addPermanentWidget(m_cancelImport);
    connect(m_cancelImport, &QPushButton::clicked, this, &MainWindow::cancelImport);

    m_importTimer = new QTimer(this);
    m_importTimer->setInterval(33);
    connect(m_importTimer, &QTimer::timeout, this, &MainWindow::pollImport);
    setImportBusy(false);

    statusBar()->showMessage(
        QStringLiteral("Ready")
    );

    // Keep the advisory visible across tabs and transient status messages.
    auto* volumeWarning = new QLabel(statusBar());
    volumeWarning->setObjectName(QStringLiteral("PrintVolumeWarning"));
    volumeWarning->setTextFormat(Qt::PlainText);
    volumeWarning->setStyleSheet(QStringLiteral(
        "QLabel { color: #422500; background-color: #ffda85; "
        "padding: 3px 7px; font-weight: bold; }"
    ));
    statusBar()->addPermanentWidget(volumeWarning);
    volumeWarning->hide();
    connect(
        transformPanel,
        &TransformPanel::printWarningChanged,
        volumeWarning,
        [volumeWarning](const QString& text)
        {
            volumeWarning->setText(text);
            volumeWarning->setVisible(!text.isEmpty());
        }
    );

    // Keep graphical failures visible independently of
    // temporary import-related status messages.
    auto* graphicsStatus = new QLabel(
        QStringLiteral("Graphics unavailable"),
        statusBar()
    );

    graphicsStatus->setTextFormat(Qt::PlainText);

    statusBar()->addPermanentWidget(graphicsStatus);

    graphicsStatus->hide();

    const auto refreshGraphicsStatus =
        [this, graphicsStatus]()
    {
        const QString previousError =
            graphicsStatus->toolTip();

        const QString error =
            m_viewport->graphicsError();

        if (error.isEmpty())
        {
            graphicsStatus->hide();

            graphicsStatus->setToolTip(QString());

            // Clear only our previous graphical diagnostic.
            // Preserve unrelated application status messages.
            if (
                !previousError.isEmpty() &&
                statusBar()->currentMessage() == previousError
            )
            {
                statusBar()->clearMessage();
            }

            return;
        }

        graphicsStatus->setToolTip(error);

        graphicsStatus->show();

        statusBar()->showMessage(error);
    };

    // Deliver state changes outside OpenGL callbacks.
    // This avoids modifying the interface during rendering
    // initialization or context destruction.
    connect(
        m_viewport,
        &Viewport::graphicsStateChanged,
        this,
        refreshGraphicsStatus,
        Qt::QueuedConnection
    );

    // Also detect failures occurring before Qt invokes
    // the viewport's initializeGL() callback.
    QTimer::singleShot(
        0,
        this,
        refreshGraphicsStatus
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

    m_openAction =
        fileMenu->addAction(
            QStringLiteral("&Open Model...")
        );

    // Use the standard platform-specific shortcut
    // for opening files, typically Ctrl+O.
    m_openAction->setShortcut(
        QKeySequence(QKeySequence::Open)
    );

    m_openAction->setStatusTip(
        QStringLiteral(
            "Open an STL or OBJ mesh file."
        )
    );

    connect(
        m_openAction,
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
    if (m_import.busy() || m_closePending)
    {
        return;
    }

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
        // Convert before launch. No Qt objects cross the thread boundary.
        m_importPath = selectedPath;
        if (!m_import.start(std::filesystem::path(selectedPath.toStdU16String())))
        {
            return;
        }
    }
    catch (const std::exception& error)
    {
        reportImportError(QString::fromUtf8(error.what()));
        return;
    }

    setImportBusy(true);
    statusBar()->showMessage(
        QStringLiteral("Loading %1...").arg(QFileInfo(selectedPath).fileName())
    );
}

void MainWindow::setImportBusy(bool busy)
{
    m_openAction->setEnabled(!busy && !m_closePending);
    m_importProgress->setVisible(busy);
    m_cancelImport->setVisible(busy);
    m_cancelImport->setEnabled(busy);
    if (busy)
    {
        m_importTimer->start();
    }
    else
    {
        m_importTimer->stop();
    }
}

void MainWindow::cancelImport()
{
    if (m_import.busy())
    {
        m_import.cancel();
        m_cancelImport->setEnabled(false);
        statusBar()->showMessage(QStringLiteral("Canceling import..."));
    }
}

void MainWindow::closeEvent(QCloseEvent* event)
{
    if (m_import.busy())
    {
        m_closePending = true;
        event->ignore();
        cancelImport();
        return;
    }
    QMainWindow::closeEvent(event);
}

void MainWindow::pollImport()
{
    if (!m_import.ready())
    {
        return;
    }

    // Stop polling before any possible nested event loop (e.g. a dialog).
    m_importTimer->stop();
    try
    {
        auto candidate = m_import.take();
        if (!candidate)
        {
            setImportBusy(false);
            statusBar()->showMessage(QStringLiteral("Import canceled."));
            if (m_closePending)
            {
                close();
            }
            return;
        }

        // The current viewport dimensions, camera and OpenGL context are
        // consulted here, never by the worker. Upload happens exactly once.
        m_viewport->replaceModel(std::move(candidate));
    }
    catch (const std::exception& error)
    {
        setImportBusy(false);
        reportImportError(QString::fromUtf8(error.what()));
        return;
    }
    catch (...)
    {
        setImportBusy(false);
        reportImportError(QStringLiteral("Unknown import failure."));
        return;
    }

    setImportBusy(false);
    presentModel(m_importPath);
}

void MainWindow::reportImportError(const QString& message)
{
    qWarning().noquote() << "Model import failed:" << message;
    statusBar()->showMessage(QStringLiteral("Model import failed."));
    QMessageBox::critical(
        this,
        QStringLiteral("Import Error"),
        QStringLiteral("Unable to load the selected model.\n\n%1").arg(message)
    );
}

void MainWindow::presentModel(const QString& selectedPath)
{
    try
    {
        // The replacement has already committed.
        // Subsequent presentation failures must not be
        // reported as unsuccessful model imports.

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
        // The new model remains active. Do not attempt
        // to restore resources that have already been released.
        qWarning().noquote()
            << "Model information update failed:"
            << QString::fromUtf8(error.what());

        statusBar()->showMessage(
            QStringLiteral(
                "Model loaded, but information update failed."
            )
        );

        QMessageBox::warning(
            this,
            QStringLiteral("Model Information Error"),
            QStringLiteral(
                "The model was loaded successfully, but "
                "its displayed information could not be "
                "fully updated.\n\n%1"
            ).arg(
                QString::fromUtf8(error.what())
            )
        );
    }
}