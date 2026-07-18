#ifndef MAINWINDOW_H
#define MAINWINDOW_H

#include <QWidget>
#include "glsimulation.h"
#include <memory>

class Mainwindow : public QWidget
{
public:
    Mainwindow();

private:
    std::shared_ptr<GlSimulation> _simulation;
};

#endif // MAINWINDOW_H
