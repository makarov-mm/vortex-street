#include "MainWindow.h"

#include "LbmCanvas.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QSize>
#include <QSpinBox>
#include <QString>

#include <initializer_list>
#include <utility>

namespace {

constexpr QSize kGridPresets[] = { { 400, 200 }, { 600, 300 }, { 900, 450 } };

// Combo boxes keep the enum value of each entry as its item data.
template <typename Enum>
QComboBox* enumCombo(std::initializer_list<std::pair<const char*, Enum>> items, Enum current) {
    auto* combo = new QComboBox;
    for (const auto& [text, value] : items)
        combo->addItem(text, std::to_underlying(value));
    combo->setCurrentIndex(combo->findData(std::to_underlying(current)));
    return combo;
}

template <typename Enum>
Enum currentEnum(const QComboBox* combo) {
    return static_cast<Enum>(combo->currentData().toInt());
}

QDoubleSpinBox* spinBox(double min, double max, double step, double value) {
    auto* spin = new QDoubleSpinBox;
    spin->setRange(min, max);
    spin->setDecimals(3);
    spin->setSingleStep(step);
    spin->setValue(value);
    return spin;
}

} // namespace

MainWindow::MainWindow(QWidget* parent)
    : QWidget(parent) {
    setWindowTitle("VortexStreet (D2Q9 lattice Boltzmann)");

    auto* canvas = new LbmCanvas;
    const LbmSolver::Settings& settings = canvas->settings();

    auto* grid = new QComboBox;
    for (const QSize size : kGridPresets)
        grid->addItem(QString("%1 x %2").arg(size.width()).arg(size.height()), size);
    grid->setCurrentIndex(grid->findData(canvas->gridSize()));

    auto* collision = enumCombo({ { "BGK", Collision::BGK }, { "MRT", Collision::MRT } }, settings.collision);
    auto* omega     = spinBox(0.6, 1.99, 0.01, settings.omega);
    auto* inflow    = spinBox(0.01, 0.14, 0.005, settings.inflow);

    auto* steps = new QSpinBox;
    steps->setRange(1, 60);
    steps->setValue(canvas->stepsPerFrame());

    auto* view = enumCombo({ { "Dye", View::Dye }, { "Speed", View::Speed },
                             { "Vorticity", View::Vorticity }, { "Density", View::Density } },
                           canvas->view());

    auto* inject = new QCheckBox("Inject dye");
    inject->setChecked(settings.injectDye);

    auto* clearObstacles = new QPushButton("Clear obstacles");
    auto* resetFlow      = new QPushButton("Reset flow");
    auto* resetScene     = new QPushButton("Reset flow + cylinder");
    auto* pause          = new QPushButton("Pause");
    pause->setCheckable(true);

    auto* hint = new QLabel("LMB: draw obstacle\nRMB: erase");
    hint->setStyleSheet("color:#889");
    auto* stats = new QLabel;
    stats->setStyleSheet("color:#8fa;font-family:monospace");

    auto* form = new QFormLayout;
    form->addRow("Grid", grid);
    form->addRow("Collision", collision);
    form->addRow("Omega", omega);
    form->addRow("Inflow u0", inflow);
    form->addRow("Steps/frame", steps);
    form->addRow("View", view);
    form->addRow(inject);
    form->addRow(clearObstacles);
    form->addRow(resetFlow);
    form->addRow(resetScene);
    form->addRow(pause);
    form->addRow(hint);
    form->addRow(stats);

    auto* panel = new QGroupBox("Parameters");
    panel->setLayout(form);
    panel->setFixedWidth(280);

    auto* layout = new QHBoxLayout(this);
    layout->addWidget(panel);
    layout->addWidget(canvas, 1);

    connect(grid, &QComboBox::currentIndexChanged, canvas, [canvas, grid] {
        canvas->setGridSize(grid->currentData().toSize());
    });
    connect(collision, &QComboBox::currentIndexChanged, canvas, [canvas, collision] {
        canvas->setCollision(currentEnum<Collision>(collision));
    });
    connect(omega, &QDoubleSpinBox::valueChanged, canvas, [canvas](double value) {
        canvas->setOmega(static_cast<float>(value));
    });
    connect(inflow, &QDoubleSpinBox::valueChanged, canvas, [canvas](double value) {
        canvas->setInflow(static_cast<float>(value));
    });
    connect(steps, &QSpinBox::valueChanged, canvas, &LbmCanvas::setStepsPerFrame);
    connect(view, &QComboBox::currentIndexChanged, canvas, [canvas, view] {
        canvas->setView(currentEnum<View>(view));
    });
    connect(inject, &QCheckBox::toggled, canvas, &LbmCanvas::setInjectDye);
    connect(clearObstacles, &QPushButton::clicked, canvas, &LbmCanvas::clearObstacles);
    connect(resetFlow, &QPushButton::clicked, canvas, &LbmCanvas::resetFlow);
    connect(resetScene, &QPushButton::clicked, canvas, &LbmCanvas::resetScene);
    connect(pause, &QPushButton::toggled, canvas, [canvas, pause](bool paused) {
        canvas->setPaused(paused);
        pause->setText(paused ? "Resume" : "Pause");
    });
    connect(canvas, &LbmCanvas::statsChanged, stats, [canvas, stats] {
        stats->setText(QString("%1 ms/step\nRe ~ %2")
                           .arg(canvas->msPerStep(), 0, 'f', 2)
                           .arg(canvas->reynolds(), 0, 'f', 0));
    });

    resize(1260, 720);
}
