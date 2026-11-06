#include "LbmCanvas.h"

#include "RowPool.h"

#include <QColor>
#include <QMouseEvent>
#include <QPainter>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>

namespace {

using namespace std::chrono_literals;

constexpr QSize kDefaultGrid(600, 300);
constexpr auto  kFrameInterval   = 16ms;   // ~60 fps
constexpr int   kStatsIntervalMs = 400;
constexpr int   kInletMargin     = 6;      // columns next to the inlet are kept free of obstacles

constexpr QRgb kBackground    = qRgb(6, 6, 10);
constexpr QRgb kObstacleColor = qRgb(120, 122, 128);

struct Rgb {
    float r, g, b;   // 0..1, clamped on conversion
};

QRgb toPixel(Rgb c) {
    return qRgb(static_cast<int>(std::clamp(c.r, 0.f, 1.f) * 255),
                static_cast<int>(std::clamp(c.g, 0.f, 1.f) * 255),
                static_cast<int>(std::clamp(c.b, 0.f, 1.f) * 255));
}

// speed is relative to the color scale: 1 = full brightness.
Rgb dyeColor(float dye, float speed) {
    const float d = std::clamp(dye, 0.f, 1.f);
    const float s = std::clamp(speed, 0.f, 1.f);
    return { d * (0.25f + 0.75f * s),
             d * (0.55f + 0.35f * s),
             d * 0.95f + (1.f - d) * 0.04f };
}

Rgb speedColor(float speed) {
    const float s = std::clamp(speed, 0.f, 1.f);
    return { std::clamp(s * 2.2f, 0.f, 1.f),
             std::clamp(s * 1.4f - 0.25f, 0.f, 1.f),
             std::clamp(0.35f * s + (s > 0.85f ? (s - 0.85f) * 4.f : 0.f), 0.f, 1.f) };
}

// Red for counterclockwise rotation, blue for clockwise; w is scaled to about -1..1.
Rgb vorticityColor(float w) {
    const float t = std::clamp(w, -1.f, 1.f);
    const Rgb   c = t >= 0.f ? Rgb{ t, 0.15f * t, 0.06f } : Rgb{ 0.05f, 0.25f * -t, -t };
    return { c.r + 0.03f, c.g + 0.03f, c.b + 0.05f };
}

Rgb densityColor(float rho) {
    const float d = std::clamp((rho - 0.97f) / 0.06f, 0.f, 1.f);
    return { d * 0.8f, (0.3f + 0.5f * d) * 0.8f, (1.f - d * 0.7f) * 0.8f };
}

} // namespace

LbmCanvas::LbmCanvas(QWidget* parent)
    : QWidget(parent)
    , m_solver(kDefaultGrid.width(), kDefaultGrid.height())
    , m_image(kDefaultGrid, QImage::Format_RGB32) {
    setMinimumSize(640, 340);
    composeImage();   // a new image holds no valid pixels yet
    connect(&m_timer, &QTimer::timeout, this, &LbmCanvas::advanceFrame);
    m_timer.start(kFrameInterval);
}

void LbmCanvas::setGridSize(QSize size) {
    m_solver.resize(size.width(), size.height());
    m_image = QImage(size, QImage::Format_RGB32);
    m_strokeEnd.reset();
    composeImage();
    update();
}

void LbmCanvas::setCollision(Collision collision) {
    m_solver.settings.collision = collision;
}

void LbmCanvas::setOmega(float omega) {
    m_solver.settings.omega = omega;
}

void LbmCanvas::setInflow(float inflow) {
    m_solver.settings.inflow = inflow;
    sceneChanged();   // the speed and vorticity color scales follow u0
}

void LbmCanvas::setInjectDye(bool inject) {
    m_solver.settings.injectDye = inject;
}

void LbmCanvas::setStepsPerFrame(int steps) {
    m_stepsPerFrame = std::max(1, steps);
}

void LbmCanvas::setView(View view) {
    m_view = view;
    sceneChanged();
}

void LbmCanvas::setPaused(bool paused) {
    m_paused = paused;
}

void LbmCanvas::resetFlow() {
    m_solver.resetFlow();
    sceneChanged();
}

void LbmCanvas::resetScene() {
    m_solver.resetScene();
    sceneChanged();
}

void LbmCanvas::clearObstacles() {
    m_solver.clearObstacles();
    sceneChanged();
}

void LbmCanvas::advanceFrame() {
    if (!m_paused) {
        QElapsedTimer timer;
        timer.start();
        for (int i = 0; i < m_stepsPerFrame; ++i)
            m_solver.step();
        m_msPerStep = static_cast<float>(timer.nsecsElapsed()) * 1e-6f / static_cast<float>(m_stepsPerFrame);

        // The dye moves once per frame, as far as the flow went in all of the frame's steps.
        m_solver.advectDye(static_cast<float>(m_stepsPerFrame));
        sceneChanged();
    }

    if (m_imageStale) {
        composeImage();
        update();
    }

    if (!m_statsClock.isValid() || m_statsClock.hasExpired(kStatsIntervalMs)) {
        emit statsChanged();
        m_statsClock.restart();
    }
}

void LbmCanvas::composeImage() {
    const int  nx    = m_solver.width();
    const int  ny    = m_solver.height();
    const auto solid = m_solver.solid();
    const auto rho   = m_solver.density();
    const auto ux    = m_solver.velocityX();
    const auto uy    = m_solver.velocityY();
    const auto dye   = m_solver.dye();
    const View view  = m_view;

    // The color scales follow the inflow speed: 1.8 u0 is the brightest speed.
    const float u0             = m_solver.settings.inflow;
    const float speedScale     = 1.f / std::max(u0 * 1.8f, 1e-4f);
    const float vorticityScale = 18.f / std::max(u0, 1e-4f) * 0.05f;
    const auto  speedAt = [&](std::size_t i) { return std::sqrt(ux[i] * ux[i] + uy[i] * uy[i]) * speedScale; };

    uchar* const    pixels = m_image.bits();   // detaches here, on the GUI thread, not in the workers
    const qsizetype stride = m_image.bytesPerLine();

    RowPool::instance().run(ny, [&](int rowBegin, int rowEnd) {
        for (int y = rowBegin; y < rowEnd; ++y) {
            auto* const line = reinterpret_cast<QRgb*>(pixels + y * stride);
            for (int x = 0; x < nx; ++x) {
                const std::size_t i = m_solver.index(x, y);
                if (solid[i]) {
                    line[x] = kObstacleColor;
                    continue;
                }

                Rgb color{};
                switch (view) {
                case View::Dye:
                    color = dyeColor(dye[i], speedAt(i));
                    break;
                case View::Speed:
                    color = speedColor(speedAt(i));
                    break;
                case View::Vorticity: {
                    float w = 0.f;   // curl of the velocity, left at zero on the border
                    if (x > 0 && x < nx - 1 && y > 0 && y < ny - 1)
                        w = ((uy[m_solver.index(x + 1, y)] - uy[m_solver.index(x - 1, y)])
                           - (ux[m_solver.index(x, y + 1)] - ux[m_solver.index(x, y - 1)])) * vorticityScale;
                    color = vorticityColor(w);
                    break;
                }
                case View::Density:
                    color = densityColor(rho[i]);
                    break;
                }
                line[x] = toPixel(color);
            }
        }
    });
    m_imageStale = false;
}

void LbmCanvas::paintEvent(QPaintEvent* /*event*/) {
    QPainter painter(this);
    painter.fillRect(rect(), QColor(kBackground));
    painter.setRenderHint(QPainter::SmoothPixmapTransform);
    painter.drawImage(imageRect(), m_image);
}

QRect LbmCanvas::imageRect() const {
    QRect area(QPoint(), gridSize().scaled(size(), Qt::KeepAspectRatio));
    area.moveCenter(rect().center());
    return area;
}

std::optional<QPointF> LbmCanvas::latticePoint(QPointF widgetPos) const {
    const QRect area = imageRect();
    if (area.isEmpty())
        return std::nullopt;
    const QPointF point((widgetPos.x() - area.x()) / area.width() * m_solver.width(),
                        (widgetPos.y() - area.y()) / area.height() * m_solver.height());
    if (point.x() < 0 || point.y() < 0 || point.x() >= m_solver.width() || point.y() >= m_solver.height())
        return std::nullopt;
    return point;
}

void LbmCanvas::mousePressEvent(QMouseEvent* event) {
    m_strokeEnd.reset();   // a new stroke
    stroke(event->position(), event->buttons());
}

void LbmCanvas::mouseMoveEvent(QMouseEvent* event) {
    stroke(event->position(), event->buttons());
}

void LbmCanvas::mouseReleaseEvent(QMouseEvent* /*event*/) {
    m_strokeEnd.reset();
}

// Draws (LMB) or erases (RMB) obstacle disks along the mouse path. The disks are
// at most half a radius apart, so a quick drag leaves no gaps.
void LbmCanvas::stroke(QPointF widgetPos, Qt::MouseButtons buttons) {
    const std::optional<QPointF> point = latticePoint(widgetPos);
    if (!point || !(buttons & (Qt::LeftButton | Qt::RightButton))) {
        m_strokeEnd.reset();
        return;
    }
    const bool  solid  = buttons.testFlag(Qt::LeftButton);
    const float radius = std::max(3.f, static_cast<float>(m_solver.height()) * 0.02f);

    const QPointF from    = m_strokeEnd.value_or(*point);
    const QPointF delta   = *point - from;
    const qreal   spacing = static_cast<qreal>(radius) / 2;
    const int     dabs    = std::max(1, static_cast<int>(std::ceil(std::hypot(delta.x(), delta.y()) / spacing)));
    for (int i = 1; i <= dabs; ++i) {
        const QPointF center = from + delta * (static_cast<qreal>(i) / dabs);
        const int     cx     = static_cast<int>(center.x());
        if (cx >= kInletMargin)
            m_solver.paintDisk(cx, static_cast<int>(center.y()), radius, solid);
    }
    m_strokeEnd = *point;
    sceneChanged();
}
