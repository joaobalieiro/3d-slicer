#pragma once

#include <QMainWindow>
#include <QString>

#include "app/ModelImport.hpp"

class QAction;
class QCloseEvent;
class QProgressBar;
class QPushButton;
class QTimer;

class Viewport;
class ModelInformationPanel;

/**
 * @brief Main graphical window of the slicer application.
 *
 * Organizes the viewport, application menus, file selection
 * commands and the fixed tabbed sidebar.
 *
 * The central workspace separates the OpenGL viewport
 * from persistent tool pages through a horizontal splitter.
 *
 * Tool pages retain their individual responsibilities
 * and remain available throughout the window lifetime.
 *
 * Updates displayed model information only after
 * successful graphical model replacement.
 *
 * Delegates mesh import and mathematical operations
 * to the corresponding independent modules.
 *
 * Graphical scene management remains the responsibility
 * of the viewport.
 */
class MainWindow : public QMainWindow
{
public:
    /**
     * @brief Constructs the main application window.
     * @param parent Optional parent widget.
     */
    explicit MainWindow(QWidget* parent = nullptr);

protected:
    /** @brief Defer closing until the current CPU stage has finished. */
    void closeEvent(QCloseEvent* event) override;

private:
    /**
     * @brief Creates the application menu actions.
     *
     * Configures file opening and application exit commands,
     * including their corresponding keyboard shortcuts.
     */
    void initializeMenus();

    /**
     * @brief Starts one background import after a successful file selection.
     * The active model remains available until GPU setup succeeds.
     */
    void openModel();

    /** @brief Collects completed CPU work on the GUI thread only. */
    void pollImport();

    /** @brief Requests cancellation without waiting on the UI thread. */
    void cancelImport();

    /** @brief Synchronizes the command, status widgets and polling timer. */
    void setImportBusy(bool busy);

    /** @brief Presents metadata only after a successful scene transaction. */
    void presentModel(const QString& selectedPath);

    /** @brief Reports a failed transaction without replacing the scene. */
    void reportImportError(const QString& message);

    slicer::app::ModelImport m_import;
    QString m_importPath;
    bool m_closePending = false;
    QAction* m_openAction = nullptr;
    QTimer* m_importTimer = nullptr;
    QProgressBar* m_importProgress = nullptr;
    QPushButton* m_cancelImport = nullptr;

    // Non-owning pointer. The viewport is managed by
    // the Qt parent-child ownership hierarchy.
    Viewport* m_viewport = nullptr;

    // Non-owning pointer to the persistent information tab.
    // Its lifetime is managed by the Qt widget hierarchy.
    ModelInformationPanel* m_modelInformationPanel = nullptr;
};