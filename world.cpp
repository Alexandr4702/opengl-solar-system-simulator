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
    constexpr auto snapshotInterval = 16ms;

    while (_isPaintThreadRun.load(std::memory_order_relaxed))
    {
        const double timeScale = _timeScale.load(std::memory_order_relaxed);
        if (timeScale > 0.0)
        {
            const double requestedStep = baseStep * timeScale;
            const int substeps = std::max(
                1, static_cast<int>(std::ceil(requestedStep / maxIntegrationStep)));
            const double stepDt = requestedStep / static_cast<double>(substeps);
            auto lastSnapshotTime = std::chrono::steady_clock::now();

            for (int step = 0; step < substeps; ++step)
            {
                if (!_isPaintThreadRun.load(std::memory_order_relaxed))
                    break;
                if (!simulateStep(stepDt))
                {
                    _timeScale.store(0.0, std::memory_order_relaxed);
                    break;
                }

                const auto currentTime = std::chrono::steady_clock::now();
                if (currentTime - lastSnapshotTime >= snapshotInterval)
                {
                    publishSnapshot();
                    lastSnapshotTime = currentTime;
                    std::this_thread::yield();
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
    if (!applyCollisionImpulses(stepDt))
        return false;

    std::vector<Eigen::Vector3d> initialAccelerations;
    if (!calculateGravityAccelerations(initialAccelerations))
        return false;

    const double halfStepSquared = 0.5 * stepDt * stepDt;
    for (std::size_t index = 0; index < _bodies.size(); ++index)
    {
        SimulationBody &body = _bodies[index];
        body.state.postition += body.state.velocity * stepDt +
                                initialAccelerations[index] * halfStepSquared;

        const double angularSpeed = body.state.angularVelocity.norm();
        if (angularSpeed > 1.0e-15)
        {
            const Eigen::Quaterniond deltaRotation(Eigen::AngleAxisd(
                angularSpeed * stepDt,
                body.state.angularVelocity / angularSpeed));
            body.state.orientation =
                (body.state.orientation * deltaRotation).normalized();
        }
    }

    std::vector<Eigen::Vector3d> finalAccelerations;
    if (!calculateGravityAccelerations(finalAccelerations))
        return false;

    constexpr double maxCoordinate = 1.0e12;
    for (std::size_t index = 0; index < _bodies.size(); ++index)
    {
        BodyState &state = _bodies[index].state;
        state.velocity +=
            0.5 * (initialAccelerations[index] + finalAccelerations[index]) * stepDt;
        state.acceleration = finalAccelerations[index];
        state.angularAcceleration.setZero();
        state.force.setZero();
        state.torque.setZero();

        const bool finite = state.postition.allFinite() &&
                            state.velocity.allFinite() &&
                            state.orientation.coeffs().allFinite();
        if (!finite || state.postition.cwiseAbs().maxCoeff() > maxCoordinate)
        {
            std::cerr << "Simulation paused: non-finite or out-of-range body state\n";
            return false;
        }
    }

    return true;
}

bool World::applyCollisionImpulses(double stepDt)
{
    if (!_collisionPipeline)
        return true;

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

        SimulationBody &body = _bodies[bodyIndex->second];
        const double impulseScale = stepDt / body.mass;
        body.state.velocity += bodyForce.force * impulseScale;
        // Until per-body inertia tensors are part of SimulationBody, mass is a
        // conservative scalar approximation for angular impulse response.
        body.state.angularVelocity += bodyForce.torque * impulseScale;
        if (!body.state.velocity.allFinite() ||
            !body.state.angularVelocity.allFinite())
            return false;
    }

    return true;
}

bool World::calculateGravityAccelerations(
    std::vector<Eigen::Vector3d> &accelerations) const
{
    accelerations.assign(_bodies.size(), Eigen::Vector3d::Zero());
    constexpr double minDistanceSquared = 1.0e-18;

    for (std::size_t i = 0; i < _bodies.size(); ++i)
    {
        for (std::size_t j = i + 1; j < _bodies.size(); ++j)
        {
            const Eigen::Vector3d displacement =
                _bodies[j].state.postition - _bodies[i].state.postition;
            const double distanceSquared = displacement.squaredNorm();
            if (!std::isfinite(distanceSquared))
                return false;
            if (distanceSquared <= minDistanceSquared)
                continue;

            const double inverseDistanceCubed =
                1.0 / (distanceSquared * std::sqrt(distanceSquared));
            const Eigen::Vector3d directionScale =
                displacement * (G * inverseDistanceCubed);
            accelerations[i] += directionScale * _bodies[j].mass;
            accelerations[j] -= directionScale * _bodies[i].mass;
        }
    }

    for (const Eigen::Vector3d &acceleration : accelerations)
    {
        if (!acceleration.allFinite())
            return false;
    }
    return true;
}
