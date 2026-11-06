#pragma once

#include <QWidget>

// The parameter panel on the left, the simulation on the right.
class MainWindow : public QWidget {
    Q_OBJECT

public:
    explicit MainWindow(QWidget* parent = nullptr);
};
