#include "world.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

World::World()
{
    _publishedSnapshot = std::make_shared<const Snapshot>();
}

World::~World()
{
    _isPaintThreadRun.store(false, std::memory_order_relaxed);
    if (_calculatingThread.joinable())
        _calculatingThread.join();
}

void World::StartSimulations()
{
    if (_started.exchange(true, std::memory_order_acq_rel))
        return;
    publishSnapshot();
    _calculatingThread = std::thread(&World::calculatingThread, this);
}

BodyId World::addBody(double mass, const BodyState &initialState)
{
    if (_started.load(std::memory_order_acquire))
        throw std::logic_error("Bodies cannot be added after the simulation starts");
    if (!std::isfinite(mass) || mass <= std::numeric_limits<double>::min())
        throw std::invalid_argument("Body mass must be finite and positive");
    const BodyId id = _nextBodyId++;
    _bodies.push_back({id, mass, initialState});
    publishSnapshot();
    return id;
}

void World::setCollisionPipeline(std::unique_ptr<collision::ICollisionPipeline> pipeline)
{
    if (_started.load(std::memory_order_acquire))
        throw std::logic_error("Collision pipeline must be configured before the simulation starts");
    _collisionPipeline = std::move(pipeline);
}

std::size_t World::bodyCount() const
{
    return _bodies.size();
}

std::shared_ptr<const World::Snapshot> World::snapshot() const
{
    return std::atomic_load_explicit(&_publishedSnapshot, std::memory_order_acquire);
}

void World::setTimeScale(double scale)
{
    if (!std::isfinite(scale))
        scale = 1.0;

    _timeScale.store(std::clamp(scale, 0.0, 10000.0), std::memory_order_relaxed);
}

double World::getTimeScale() const
{
    return _timeScale.load(std::memory_order_relaxed);
}

void World::calculatingThread()
{
    using namespace std::literals::chrono_literals;

    while (_isPaintThreadRun.load(std::memory_order_relaxed))
    {
        const double timeScale = _timeScale.load(std::memory_order_relaxed);
        if (timeScale > 0.0)
        {
            const double requestedStep = baseStep * timeScale;
            const int substeps = std::max(
                1, static_cast<int>(std::ceil(requestedStep / maxIntegrationStep)));
            const double stepDt = requestedStep / static_cast<double>(substeps);

            for (int step = 0; step < substeps; ++step)
            {
                if (!_isPaintThreadRun.load(std::memory_order_relaxed))
                    break;
                if (!simulateStep(stepDt))
                {
                    _timeScale.store(0.0, std::memory_order_relaxed);
                    break;
                }
            }
            publishSnapshot();
        }
        std::this_thread::sleep_for(15ms);
    }
}

void World::publishSnapshot()
{
    auto next = std::make_shared<Snapshot>();
    next->reserve(_bodies.size());
    for (const SimulationBody &body : _bodies)
        next->push_back({body.id, body.state});
    std::atomic_store_explicit(
        &_publishedSnapshot, std::shared_ptr<const Snapshot>(std::move(next)),
        std::memory_order_release);
}

bool World::simulateStep(double stepDt)
{
    if (!calcForcesAccelrations(stepDt))
        return false;

    for (SimulationBody &body : _bodies)
    {
        BodyState param(body.state);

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

        body.state = std::move(param);
    }

    return true;
}

bool World::calcForcesAccelrations(double stepDt)
{
    std::vector<BodyState> states;
    states.reserve(_bodies.size());

    for (const SimulationBody &body : _bodies)
    {
        states.push_back(body.state);
        states.back().force = Eigen::Vector3d::Zero();
        states.back().torque = Eigen::Vector3d::Zero();
    }

    constexpr double minDistanceSquared = 1.0e-18;
    if (_collisionPipeline)
    {
        const std::vector<collision::BodyForce> collisionForces =
            _collisionPipeline->computeForces(_bodies, stepDt);
        std::unordered_map<BodyId, std::size_t> bodyIndices;
        bodyIndices.reserve(_bodies.size());
        for (std::size_t index = 0; index < _bodies.size(); ++index)
            bodyIndices.emplace(_bodies[index].id, index);

        for (const collision::BodyForce &bodyForce : collisionForces)
        {
            const auto bodyIndex = bodyIndices.find(bodyForce.bodyId);
            if (bodyIndex == bodyIndices.end() || !bodyForce.force.allFinite() ||
                !bodyForce.torque.allFinite())
                return false;
            states[bodyIndex->second].force += bodyForce.force;
            states[bodyIndex->second].torque += bodyForce.torque;
        }
    }

    for (std::size_t i = 0; i < states.size(); ++i)
    {
        for (std::size_t j = i + 1; j < states.size(); ++j)
        {
            const Eigen::Vector3d displacement = states[j].postition - states[i].postition;
            const double distanceSquared = displacement.squaredNorm();
            if (!std::isfinite(distanceSquared) || distanceSquared <= minDistanceSquared)
                continue;

            const double forceScale = G * _bodies[i].mass * _bodies[j].mass /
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
        const double mass = _bodies[i].mass;
        if (!std::isfinite(mass) || mass <= std::numeric_limits<double>::min())
            return false;

        states[i].acceleration = states[i].force / mass;
        // Until per-body inertia tensors are part of SimulationBody, mass is a
        // conservative scalar approximation for angular response.
        states[i].angularAcceleration = states[i].torque / mass;
        if (!states[i].acceleration.allFinite() ||
            !states[i].angularAcceleration.allFinite())
            return false;

        _bodies[i].state = std::move(states[i]);
    }

    return true;
}
