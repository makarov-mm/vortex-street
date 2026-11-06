#pragma once

#include "LbmSolver.h"

#include <QElapsedTimer>
#include <QImage>
#include <QPointF>
#include <QRect>
#include <QSize>
#include <QTimer>
#include <QWidget>

#include <optional>

enum class View : int { Dye, Speed, Vorticity, Density };

// Runs the simulation on a timer and shows it scaled to fit.
// LMB drag draws obstacles, RMB drag erases them.
class LbmCanvas : public QWidget {
    Q_OBJECT

public:
    explicit LbmCanvas(QWidget* parent = nullptr);

    QSize gridSize() const { return { m_solver.width(), m_solver.height() }; }
    const LbmSolver::Settings& settings() const { return m_solver.settings; }
    int  stepsPerFrame() const { return m_stepsPerFrame; }
    View view() const { return m_view; }

    void setGridSize(QSize size);   // new grid with the default scene
    void setCollision(Collision collision);
    void setOmega(float omega);
    void setInflow(float inflow);
    void setInjectDye(bool inject);
    void setStepsPerFrame(int steps);
    void setView(View view);
    void setPaused(bool paused);

    void resetFlow();
    void resetScene();
    void clearObstacles();

    float msPerStep() const { return m_msPerStep; }
    float reynolds() const  { return m_solver.reynolds(); }

signals:
    void statsChanged();   // a few times per second

protected:
    void paintEvent(QPaintEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;

private:
    void advanceFrame();
    void composeImage();
    void sceneChanged() { m_imageStale = true; }   // recompose at the next frame, even when paused
    QRect imageRect() const;                       // where the lattice is drawn, aspect ratio kept
    std::optional<QPointF> latticePoint(QPointF widgetPos) const;
    void stroke(QPointF widgetPos, Qt::MouseButtons buttons);

    LbmSolver     m_solver;
    QImage        m_image;
    QTimer        m_timer;
    QElapsedTimer m_statsClock;
    View          m_view          = View::Dye;
    int           m_stepsPerFrame = 12;
    bool          m_paused        = false;
    bool          m_imageStale    = true;
    float         m_msPerStep     = 0.0f;
    std::optional<QPointF> m_strokeEnd;   // lattice position where the current stroke left off
};
