#include <QApplication>
#include <QSurfaceFormat>

#include "ui/MainWindow.hpp"

int main(int argc, char* argv[])
{
    // Request a modern desktop OpenGL context for rendering.
    QSurfaceFormat format;

    format.setRenderableType(QSurfaceFormat::OpenGL);
    format.setVersion(3, 3);
    format.setProfile(QSurfaceFormat::CoreProfile);

    // Request buffers for depth testing and future stencil operations.
    format.setDepthBufferSize(24);
    format.setStencilBufferSize(8);

    // Configure the default format before Qt creates any graphical contexts.
    QSurfaceFormat::setDefaultFormat(format);

    QApplication app(argc, argv);

    MainWindow window;

    window.show();

    return app.exec();
}