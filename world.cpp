#include "world.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>

World::World()
{
}

World::~World()
{
    _isPaintThreadRun.store(false, std::memory_order_relaxed);
    if (_calculatingThread.joinable())
        _calculatingThread.join();
}

void World::StartSimulations()
{
    _calculatingThread = std::thread(&World::calculatingThread, this);
}

void World::setTimeScale(double scale)
{
    if (!std::isfinite(scale))
        scale = 1.0;

    _timeScale.store(std::clamp(scale, 0.0, 1000000.0), std::memory_order_relaxed);
}

double World::getTimeScale() const
{
    return _timeScale.load(std::memory_order_relaxed);
}

void World::calculatingThread()
{
    using namespace std::literals::chrono_literals;

    auto previousUpdate = std::chrono::steady_clock::now();

    while (_isPaintThreadRun.load(std::memory_order_relaxed))
    {
        const auto currentUpdate = std::chrono::steady_clock::now();
        const double elapsedSeconds = std::clamp(
            std::chrono::duration<double>(currentUpdate - previousUpdate).count(), 0.0, 0.25);
        previousUpdate = currentUpdate;

        const double timeScale = _timeScale.load(std::memory_order_relaxed);
        if (timeScale > 0.0)
        {
            // Simulation time is measured in minutes. At 1x, one real second advances
            // the world by one simulated second.
            const double elapsedSimulationMinutes = elapsedSeconds * timeScale / 60.0;
            // Preserve the original precision through 10,000x. Above that, increase
            // the maximum substep gradually so the highest speeds remain responsive.
            const double maxStepDt = std::clamp(
                dt * std::sqrt(timeScale / 10000.0), dt, 1.0);
            const int substeps = std::max(
                1, static_cast<int>(std::ceil(elapsedSimulationMinutes / maxStepDt)));
            const double stepDt = elapsedSimulationMinutes / static_cast<double>(substeps);

            for (int step = 0; step < substeps; ++step)
            {
                if (!simulateStep(stepDt))
                {
                    _timeScale.store(0.0, std::memory_order_relaxed);
                    break;
                }
            }
        }
        std::this_thread::sleep_for(15ms);
    }
}

bool World::simulateStep(double stepDt)
{
    if (!calcForcesAccelrations())
        return false;

    for (Body &body : _bodies)
    {
        Body::BodyKinematicParametrs param(body.getBodyKinematicParametrs());

        param.velocity += param.acceleration * stepDt;
        param.postition += param.velocity * stepDt;
        param.angularVelocity += param.angularAcceleration * stepDt;

        Eigen::Quaterniond deltaRotation;
        deltaRotation.vec() = param.angularVelocity * stepDt / 2.0;
        const double omega2 = param.angularVelocity.squaredNorm();
        deltaRotation.w() = 1.0 - omega2 * stepDt * stepDt / 8.0;
        param.orientation = (param.orientation * deltaRotation).normalized();

        const bool finite = param.postition.allFinite() &&
                            param.velocity.allFinite() &&
                            param.orientation.coeffs().allFinite();
        constexpr double maxCoordinate = 1.0e12;
        if (!finite || param.postition.cwiseAbs().maxCoeff() > maxCoordinate)
        {
            std::cerr << "Simulation paused: non-finite or out-of-range body state\n";
            return false;
        }

        body.setBodyKinematicParametrs(std::move(param));
    }

    return true;
}

bool World::calcForcesAccelrations()
{
    std::vector<Body::BodyKinematicParametrs> states;
    states.reserve(_bodies.size());

    for (const Body &body : _bodies)
    {
        states.push_back(body.getBodyKinematicParametrs());
        states.back().force = Eigen::Vector3d::Zero();
    }

    constexpr double minDistanceSquared = 1.0e-18;
    for (std::size_t i = 0; i < states.size(); ++i)
    {
        for (std::size_t j = i + 1; j < states.size(); ++j)
        {
            const Eigen::Vector3d displacement = states[j].postition - states[i].postition;
            const double distanceSquared = displacement.squaredNorm();
            if (!std::isfinite(distanceSquared) || distanceSquared <= minDistanceSquared)
                continue;

            const double forceScale = G * _bodies[i].getMass() * _bodies[j].getMass() /
                                      (distanceSquared * std::sqrt(distanceSquared));
            if (!std::isfinite(forceScale))
                return false;

            const Eigen::Vector3d force = displacement * forceScale;
            states[i].force += force;
            states[j].force -= force;
        }
    }

    for (std::size_t i = 0; i < states.size(); ++i)
    {
        const double mass = _bodies[i].getMass();
        if (!std::isfinite(mass) || mass <= std::numeric_limits<double>::min())
            return false;

        states[i].acceleration = states[i].force / mass;
        if (!states[i].acceleration.allFinite())
            return false;

        _bodies[i].setBodyKinematicParametrs(std::move(states[i]));
    }

    return true;
}
