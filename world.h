#ifndef WORLD_H
#define WORLD_H
#include <vector>
#include <string>
#include <unordered_map>
#include <set>
#include <chrono>
#include <functional>
#include <atomic>

#include <eigen/Eigen/Core>
#include <eigen/Eigen/Geometry>
#include <thread>
#include "body.h"

/*
@brief Class that contains bodies and performs the world evolution calculation.
*/
class World
{
public:
    World();
    ~World();
    void StartSimulations();
    void setTimeScale(double scale);
    double getTimeScale() const;
    std::vector<Body> _bodies;
    void calculatingThread();

private:
    using BodyState = Body::BodyKinematicParametrs;
    bool simulateStep(std::vector<BodyState> &states,
                      const std::vector<double> &masses, double stepDt) const;
    bool calcAccelerations(std::vector<BodyState> &states,
                           const std::vector<double> &masses) const;
    std::thread _calculatingThread;
    std::atomic<bool> _isPaintThreadRun = true;
    // Simulation units: Earth radius, Earth mass and minute.
    double dt = 0.1;
    const double G = 0.00554906423735494;
    std::atomic<double> _timeScale = 1.0;
};

template <typename T, typename U>
T &&rungeKutta4(T &vec, U dt)
{
}

#endif // WORLD_H
