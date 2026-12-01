#pragma once

#include "ORCA-VO/Orca.h"

#include <QElapsedTimer>
#include <QOpenGLFunctions>
#include <QOpenGLWidget>
#include <QTimer>

class PruebasRapido : public QOpenGLWidget, protected QOpenGLFunctions {
public:
    explicit PruebasRapido(QWidget* parent = nullptr);

protected:
    void initializeGL() override;
    void resizeGL(int width, int height) override;
    void paintGL() override;

private slots:
    void advanceSimulation();

private:
    ORCA planner_;
    QTimer timer_;
    QElapsedTimer clock_;
};