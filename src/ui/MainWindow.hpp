#pragma once

#include <QMainWindow>

/**
 * @brief Main graphical window of the slicer application.
 *
 * Organizes the viewport and future interface components,
 * including menus, toolbars and information panels.
 *
 * Domain logic and mathematical operations are delegated
 * to their corresponding independent modules.
 */
class MainWindow : public QMainWindow
{
public:
    /**
     * @brief Constructs the main application window.
     * @param parent Optional parent widget.
     */
    explicit MainWindow(QWidget* parent = nullptr);
};