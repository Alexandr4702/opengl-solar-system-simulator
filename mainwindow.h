#ifndef MAINWINDOW_H
#define MAINWINDOW_H

#include <QWidget>
#include "glsimulation.h"

class Mainwindow : public QWidget
{
public:
    Mainwindow();

private:
    GlSimulation *_simulation = nullptr;
};

#endif // MAINWINDOW_H
