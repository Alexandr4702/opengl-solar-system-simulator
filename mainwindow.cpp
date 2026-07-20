#include "mainwindow.h"

#include <QFrame>
#include <QLabel>
#include <QPushButton>
#include <QSlider>
#include <QVBoxLayout>
#include <QHBoxLayout>

#include <algorithm>
#include <cmath>

namespace
{
constexpr int timeSliderZero = 501;
// World clamps the multiplier to 10^4. Keeping the UI at the same limit
// avoids displaying values that the simulation cannot apply.
constexpr int timeSliderMaximum = 1501;
constexpr double timeSliderStepsPerDecade = 250.0;

int logarithmicSliderValue(double scale, int zeroExponentValue, double stepsPerDecade,
                           int minimum, int maximum)
{
    if (!std::isfinite(scale) || scale <= 0.0)
        return minimum;
    return std::clamp(static_cast<int>(std::lround(zeroExponentValue +
                                                   stepsPerDecade * std::log10(scale))),
                      minimum, maximum);
}
}

Mainwindow::Mainwindow()
{
    resize(1100, 700);

    auto *mainLayout = new QHBoxLayout(this);
    mainLayout->setContentsMargins(0, 0, 0, 0);

    _simulation = new GlSimulation(this);
    mainLayout->addWidget(_simulation, 1);
    const auto &initialScales = _simulation->initialScaleSettings();
    const int defaultTimeSliderValue = initialScales.time <= 0.0
                                           ? 0
                                           : logarithmicSliderValue(initialScales.time, timeSliderZero,
                                                                    timeSliderStepsPerDecade, 1,
                                                                    timeSliderMaximum);
    const int defaultDistanceSliderValue = logarithmicSliderValue(
        initialScales.orbitalDistance, 1000, 250.0, 0, 1000);
    const int defaultBodySliderValue = logarithmicSliderValue(initialScales.body, 250, 250.0, 0, 1000);
    const int defaultSunSliderValue = logarithmicSliderValue(initialScales.sun, 500, 250.0, 0, 1000);
    const int defaultSmallObjectSliderValue = logarithmicSliderValue(
        initialScales.smallObject, 400, 200.0, 0, 1200);

    auto *controlPanel = new QFrame(this);
    controlPanel->setFixedWidth(280);
    controlPanel->setFrameShape(QFrame::StyledPanel);
    auto *controls = new QVBoxLayout(controlPanel);

    auto *title = new QLabel(QStringLiteral("Simulation Controls"), controlPanel);
    QFont titleFont = title->font();
    titleFont.setBold(true);
    title->setFont(titleFont);
    controls->addWidget(title);

    auto addSlider = [controls, controlPanel](const QString &name) {
        auto *nameLabel = new QLabel(name, controlPanel);
        auto *valueLabel = new QLabel(controlPanel);
        auto *slider = new QSlider(Qt::Horizontal, controlPanel);
        controls->addWidget(nameLabel);
        controls->addWidget(slider);
        controls->addWidget(valueLabel);
        return std::pair<QSlider *, QLabel *>(slider, valueLabel);
    };

    const auto timeControls = addSlider(QStringLiteral("Time Scale"));
    QSlider *timeSlider = timeControls.first;
    QLabel *timeValue = timeControls.second;
    timeSlider->setRange(0, timeSliderMaximum);
    timeSlider->setValue(defaultTimeSliderValue);
    connect(timeSlider, &QSlider::valueChanged, this, [this, timeValue](int value) {
        const double scale = value == 0
                                 ? 0.0
                                 : std::pow(10.0, (value - timeSliderZero) /
                                                      timeSliderStepsPerDecade);
        _simulation->setTimeScale(scale);
        timeValue->setText(value == 0 ? QStringLiteral("Paused")
                                      : QStringLiteral("%1×").arg(scale, 0, 'g', 4));
    });
    timeSlider->valueChanged(timeSlider->value());

    const auto distanceControls = addSlider(QStringLiteral("Orbital Distance Scale"));
    QSlider *distanceSlider = distanceControls.first;
    QLabel *distanceValue = distanceControls.second;
    distanceSlider->setRange(0, 1000);
    distanceSlider->setValue(defaultDistanceSliderValue);
    connect(distanceSlider, &QSlider::valueChanged, this, [this, distanceValue](int value) {
        const double scale = std::pow(10.0, (value - 1000) / 250.0);
        _simulation->setDistanceScale(scale);
        distanceValue->setText(QStringLiteral("%1×").arg(scale, 0, 'g', 4));
    });
    distanceSlider->valueChanged(distanceSlider->value());

    const auto bodyControls = addSlider(QStringLiteral("Planets and Moon Scale"));
    QSlider *bodySlider = bodyControls.first;
    QLabel *bodyValue = bodyControls.second;
    bodySlider->setRange(0, 1000);
    bodySlider->setValue(defaultBodySliderValue);
    connect(bodySlider, &QSlider::valueChanged, this, [this, bodyValue](int value) {
        const double scale = std::pow(10.0, (value - 250) / 250.0);
        _simulation->setBodyScale(scale);
        bodyValue->setText(QStringLiteral("%1×").arg(scale, 0, 'g', 4));
    });
    bodySlider->valueChanged(bodySlider->value());

    const auto sunControls = addSlider(QStringLiteral("Sun Scale"));
    QSlider *sunSlider = sunControls.first;
    QLabel *sunValue = sunControls.second;
    sunSlider->setRange(0, 1000);
    sunSlider->setValue(defaultSunSliderValue);
    connect(sunSlider, &QSlider::valueChanged, this, [this, sunValue](int value) {
        const double scale = std::pow(10.0, (value - 500) / 250.0);
        _simulation->setSunScale(scale);
        sunValue->setText(QStringLiteral("%1×").arg(scale, 0, 'g', 4));
    });
    sunSlider->valueChanged(sunSlider->value());

    const auto smallObjectControls = addSlider(QStringLiteral("Small Object Scale"));
    QSlider *smallObjectSlider = smallObjectControls.first;
    QLabel *smallObjectValue = smallObjectControls.second;
    smallObjectSlider->setRange(0, 1200);
    smallObjectSlider->setValue(defaultSmallObjectSliderValue);
    connect(smallObjectSlider, &QSlider::valueChanged, this, [this, smallObjectValue](int value) {
        const double scale = std::pow(10.0, (value - 400) / 200.0);
        _simulation->setSmallObjectScale(scale);
        smallObjectValue->setText(QStringLiteral("%1×").arg(scale, 0, 'g', 4));
    });
    smallObjectSlider->valueChanged(smallObjectSlider->value());

    auto *resetCameraButton = new QPushButton(QStringLiteral("Reset Camera"), controlPanel);
    connect(resetCameraButton, &QPushButton::clicked, this, [this]() {
        _simulation->resetCamera();
    });
    controls->addWidget(resetCameraButton);

    auto *presetLabel = new QLabel(QStringLiteral("Scale Presets"), controlPanel);
    controls->addWidget(presetLabel);

    auto *presetButtons = new QHBoxLayout();
    auto *overviewButton = new QPushButton(QStringLiteral("Overview"), controlPanel);
    auto *realScaleButton = new QPushButton(QStringLiteral("Real Scale"), controlPanel);
    overviewButton->setToolTip(
        QStringLiteral("Compress orbits and enlarge planets for navigation"));
    realScaleButton->setToolTip(
        QStringLiteral("Preserve the real size ratio between the Sun and planets"));

    connect(overviewButton, &QPushButton::clicked, this,
            [distanceSlider, bodySlider, sunSlider, smallObjectSlider]() {
                distanceSlider->setValue(logarithmicSliderValue(0.0002, 1000, 250.0, 0, 1000));
                bodySlider->setValue(logarithmicSliderValue(1.0, 250, 250.0, 0, 1000));
                sunSlider->setValue(logarithmicSliderValue(0.01, 500, 250.0, 0, 1000));
                smallObjectSlider->setValue(logarithmicSliderValue(1.0, 400, 200.0, 0, 1200));
            });
    connect(realScaleButton, &QPushButton::clicked, this,
            [distanceSlider, bodySlider, sunSlider, smallObjectSlider]() {
                distanceSlider->setValue(logarithmicSliderValue(0.002, 1000, 250.0, 0, 1000));
                bodySlider->setValue(logarithmicSliderValue(0.1, 250, 250.0, 0, 1000));
                sunSlider->setValue(logarithmicSliderValue(0.1, 500, 250.0, 0, 1000));
                smallObjectSlider->setValue(logarithmicSliderValue(1.0, 400, 200.0, 0, 1200));
            });

    presetButtons->addWidget(overviewButton);
    presetButtons->addWidget(realScaleButton);
    controls->addLayout(presetButtons);

    controls->addStretch(1);
    mainLayout->addWidget(controlPanel);
}
