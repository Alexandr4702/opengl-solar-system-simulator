#include "world.h"

#include <cassert>
#include <cmath>
#include <stdexcept>
#include <thread>
#include <chrono>
#include <atomic>
#include <memory>

namespace
{
class RecordingCollisionPipeline final : public collision::ICollisionPipeline
{
public:
    void registerSurface(BodyId, collision::CollisionSurfaceDescription) override {}
    void unregisterBody(BodyId) override {}
    std::vector<collision::BodyForce> computeForces(
        const std::vector<SimulationBody> &, double) override
    {
        computeForceCalls.fetch_add(1, std::memory_order_relaxed);
        return {};
    }

    std::atomic<int> computeForceCalls = 0;
};

class RecordingMeshCooker final : public collision::IMeshCooker
{
public:
    collision::CookedTriangleMeshPtr cook(
        const collision::CollisionSurfaceDescription &) override
    {
        ++calls;
        return std::make_shared<collision::CookedTriangleMesh>();
    }

    int calls = 0;
};

class RecordingCollisionDetector final : public collision::ICollisionDetector
{
public:
    void registerGeometry(collision::CollisionBodyGeometry geometry) override
    {
        registeredBody = geometry.bodyId;
        hasMesh = static_cast<bool>(geometry.mesh);
    }
    void unregisterBody(BodyId) override {}
    std::vector<collision::OverlapRegion> detectOverlaps(
        const std::vector<SimulationBody> &, double) override
    {
        ++detectCalls;
        return {};
    }

    BodyId registeredBody = 0;
    bool hasMesh = false;
    int detectCalls = 0;
};
} // namespace

int main()
{
    {
        auto cooker = std::make_unique<RecordingMeshCooker>();
        auto detector = std::make_unique<RecordingCollisionDetector>();
        RecordingMeshCooker *cookerObserver = cooker.get();
        RecordingCollisionDetector *detectorObserver = detector.get();
        collision::CollisionPipeline pipeline(std::move(cooker), std::move(detector));
        collision::CollisionSurfaceDescription surface;
        surface.source = collision::ModelMeshSource{"body.obj", "collision"};
        pipeline.registerSurface(42, std::move(surface));
        assert(pipeline.registeredSurfaceCount() == 1);
        assert(cookerObserver->calls == 1);
        assert(detectorObserver->registeredBody == 42);
        assert(detectorObserver->hasMesh);
        pipeline.computeForces({}, 0.1);
        assert(detectorObserver->detectCalls == 1);
    }

    World world;
    BodyState star;
    BodyState planet;
    planet.postition = {10.0, 0.0, 0.0};

    world.addBody(1000.0, star);
    world.addBody(1.0, planet);

    assert(world.bodyCount() == 2);
    const auto snapshot = world.snapshot();
    assert(snapshot->size() == 2);
    assert((*snapshot)[1].state.postition.isApprox(planet.postition));

    world.setTimeScale(20000.0);
    assert(std::abs(world.getTimeScale() - 10000.0) < 1.0e-12);

    bool rejectedInvalidMass = false;
    try
    {
        world.addBody(0.0, BodyState{});
    }
    catch (const std::invalid_argument &)
    {
        rejectedInvalidMass = true;
    }
    assert(rejectedInvalidMass);

    auto collisionPipeline = std::make_unique<RecordingCollisionPipeline>();
    RecordingCollisionPipeline *collisionPipelineObserver = collisionPipeline.get();
    world.setCollisionPipeline(std::move(collisionPipeline));
    world.StartSimulations();
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    const auto acceleratedSnapshot = world.snapshot();
    for (const BodySnapshot &body : *acceleratedSnapshot)
    {
        const BodyState &state = body.state;
        assert(state.postition.allFinite());
        assert(state.velocity.allFinite());
        assert(state.orientation.coeffs().allFinite());
    }
    assert(collisionPipelineObserver->computeForceCalls.load(std::memory_order_relaxed) > 0);
    return 0;
}
