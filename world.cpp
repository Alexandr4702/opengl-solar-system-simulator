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
    constexpr int publishCheckIntervalSteps = 16;
    constexpr auto publishInterval = 2ms;

    std::vector<BodyState> states;
    std::vector<double> masses;
    states.reserve(_bodies.size());
    masses.reserve(_bodies.size());
    for (const Body &body : _bodies)
    {
        states.push_back(body.getBodyKinematicParametrs());
        masses.push_back(body.getMass());
        if (!std::isfinite(masses.back()) ||
            masses.back() <= std::numeric_limits<double>::min())
        {
            std::cerr << "Simulation cannot start: invalid body mass\n";
            _timeScale.store(0.0, std::memory_order_relaxed);
            return;
        }
    }

    const auto publishStates = [this, &states]() {
        for (std::size_t index = 0; index < states.size(); ++index)
            _bodies[index].setBodyKinematicParametrs(states[index]);
    };

    auto previousUpdate = std::chrono::steady_clock::now();
    auto previousPublish = previousUpdate;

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

            bool validState = true;
            for (int step = 0; step < substeps; ++step)
            {
                if (!simulateStep(states, masses, stepDt))
                {
                    _timeScale.store(0.0, std::memory_order_relaxed);
                    validState = false;
                    break;
                }

                if ((step + 1) % publishCheckIntervalSteps == 0)
                {
                    const auto publishTime = std::chrono::steady_clock::now();
                    if (publishTime - previousPublish >= publishInterval)
                    {
                        publishStates();
                        previousPublish = publishTime;
                    }
                }
            }

            if (validState)
            {
                publishStates();
                previousPublish = std::chrono::steady_clock::now();
            }
        }
        std::this_thread::sleep_for(15ms);
    }
}

bool World::simulateStep(std::vector<BodyState> &states,
                         const std::vector<double> &masses, double stepDt) const
{
    if (!calcAccelerations(states, masses))
        return false;

    for (BodyState &param : states)
    {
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

    }

    return true;
}

bool World::calcAccelerations(std::vector<BodyState> &states,
                              const std::vector<double> &masses) const
{
    if (states.size() != masses.size())
        return false;

    for (BodyState &state : states)
    {
        state.force.setZero();
        state.acceleration.setZero();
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

            const double accelerationScale =
                G / (distanceSquared * std::sqrt(distanceSquared));
            if (!std::isfinite(accelerationScale))
                return false;

            states[i].acceleration += displacement * (accelerationScale * masses[j]);
            states[j].acceleration -= displacement * (accelerationScale * masses[i]);
        }
    }

    for (const BodyState &state : states)
    {
        if (!state.acceleration.allFinite())
            return false;
    }

    return true;
}
