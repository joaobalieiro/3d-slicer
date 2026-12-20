#pragma once

#include <QMainWindow>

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

private:
    /**
     * @brief Creates the application menu actions.
     *
     * Configures file opening and application exit commands,
     * including their corresponding keyboard shortcuts.
     */
    void initializeMenus();

    /**
     * @brief Opens the model selection dialog and imports a file.
     *
     * Supports STL and OBJ through the common mesh loading
     * interface.
     *
     * Reports import and graphical initialization failures
     * through the graphical interface.
     *
     * Transfers the successfully loaded candidate to the
     * viewport for transactional model replacement.
     *
     * Canceling file selection or failing to prepare the
     * candidate preserves the previously loaded scene.
     */
    void openModel();

    // Non-owning pointer. The viewport is managed by
    // the Qt parent-child ownership hierarchy.
    Viewport* m_viewport = nullptr;

    // Non-owning pointer to the persistent information tab.
    // Its lifetime is managed by the Qt widget hierarchy.
    ModelInformationPanel* m_modelInformationPanel = nullptr;
};