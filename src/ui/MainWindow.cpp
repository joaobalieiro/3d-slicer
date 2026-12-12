#include "MainWindow.hpp"
#include "Viewport.hpp"

MainWindow::MainWindow(QWidget* parent)
    : QMainWindow(parent)
{
    setWindowTitle("3D Slicer");

    resize(1280, 720);

    setMinimumSize(800, 600);

    auto* viewport = new Viewport(this);

    setCentralWidget(viewport);
}