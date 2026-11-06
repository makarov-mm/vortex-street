// VortexStreet: 2D lattice Boltzmann (D2Q9) channel flow. A Kármán vortex street
// behind a cylinder, passive dye, mouse-drawn obstacles, dye / speed / vorticity /
// density views.

#include "MainWindow.h"

#include <QApplication>
#include <QColor>
#include <QPalette>

namespace {

QPalette darkPalette() {
    QPalette palette;
    palette.setColor(QPalette::Window,     QColor(37, 37, 42));
    palette.setColor(QPalette::WindowText, QColor(220, 220, 224));
    palette.setColor(QPalette::Base,       QColor(28, 28, 32));
    palette.setColor(QPalette::Text,       QColor(220, 220, 224));
    palette.setColor(QPalette::Button,     QColor(48, 48, 54));
    palette.setColor(QPalette::ButtonText, QColor(220, 220, 224));
    palette.setColor(QPalette::Highlight,  QColor(70, 120, 200));
    return palette;
}

} // namespace

int main(int argc, char* argv[]) {
    QApplication app(argc, argv);
    QApplication::setStyle("Fusion");
    QApplication::setPalette(darkPalette());

    MainWindow window;
    window.show();
    return QApplication::exec();
}
