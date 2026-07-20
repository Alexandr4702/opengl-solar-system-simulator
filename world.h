#ifndef WORLD_H
#define WORLD_H
#include <vector>
#include <string>
#include <unordered_map>
#include <set>
#include <chrono>
#include <functional>
#include <atomic>
#include <memory>
#include <mutex>

#include <eigen/Eigen/Core>
#include <eigen/Eigen/Geometry>
#include <thread>
#include "simulation_types.h"
#include "collision/collision_pipeline.h"

/*
@brief Class that contains bodies and performs the world evolution calculation.
*/
class World
{
public:
    using Snapshot = std::vector<BodySnapshot>;

    World();
    ~World();
    void StartSimulations();
    void setTimeScale(double scale);
    double getTimeScale() const;
    BodyId addBody(double mass, const BodyState &initialState);
    void setCollisionPipeline(std::unique_ptr<collision::ICollisionPipeline> pipeline);
    std::size_t bodyCount() const;
    std::shared_ptr<const Snapshot> snapshot() const;

private:
    void calculatingThread();
    bool simulateStep(double stepDt);
    bool applyCollisionImpulses(double stepDt);
    bool calculateGravityAccelerations(
        std::vector<Eigen::Vector3d> &accelerations) const;
    void publishSnapshot();
    std::vector<SimulationBody> _bodies;
    std::shared_ptr<const Snapshot> _publishedSnapshot;
    std::unique_ptr<collision::ICollisionPipeline> _collisionPipeline;
    BodyId _nextBodyId = 1;
    std::thread _calculatingThread;
    std::atomic<bool> _isPaintThreadRun = true;
    std::atomic<bool> _started = false;
    // Simulation units: Earth radius, Earth mass and minute.
    static constexpr double baseStep = 0.1;
    static constexpr double maxIntegrationStep = 5.0;
    const double G = 0.00554906423735494;
    std::atomic<double> _timeScale = 1.0;
};

template <typename T, typename U>
T &&rungeKutta4(T &vec, U dt)
{
}

#endif // WORLD_H
