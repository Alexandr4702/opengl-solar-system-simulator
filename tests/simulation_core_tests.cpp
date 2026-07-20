#include "world.h"
#include "collision/simple_collision.h"

#include <cassert>
#include <cmath>
#include <stdexcept>
#include <thread>
#include <chrono>
#include <atomic>
#include <filesystem>
#include <iostream>
#include <memory>

#include <boost/property_tree/json_parser.hpp>
#include <boost/property_tree/ptree.hpp>

#ifndef TEST_RESOURCE_DIR
#define TEST_RESOURCE_DIR "../resources"
#endif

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

class UnitBoxMeshCooker final : public collision::IMeshCooker
{
public:
    collision::CookedTriangleMeshPtr cook(
        const collision::CollisionSurfaceDescription &description) override
    {
        auto mesh = std::make_shared<collision::CookedTriangleMesh>();
        const double radius = description.localScale.cwiseAbs().maxCoeff();
        mesh->localBounds.minimum = Eigen::Vector3d::Constant(-radius);
        mesh->localBounds.maximum = Eigen::Vector3d::Constant(radius);
        mesh->boundingRadius = std::sqrt(3.0) * radius;
        mesh->vertices = {{-radius, -radius, -radius}, {radius, -radius, -radius},
                          {radius, radius, -radius}, {-radius, radius, -radius},
                          {-radius, -radius, radius}, {radius, -radius, radius},
                          {radius, radius, radius}, {-radius, radius, radius}};
        mesh->triangles = {{0, 2, 1}, {0, 3, 2}, {4, 5, 6}, {4, 6, 7},
                           {0, 1, 5}, {0, 5, 4}, {1, 2, 6}, {1, 6, 5},
                           {2, 3, 7}, {2, 7, 6}, {3, 0, 4}, {3, 4, 7}};
        return mesh;
    }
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

    {
        collision::SweepAndPruneBroadPhase broadPhase;
        broadPhase.rebuild({
            {1, {{-1.0, -1.0, -1.0}, {1.0, 1.0, 1.0}}, {}},
            {2, {{0.5, -1.0, -1.0}, {2.5, 1.0, 1.0}}, {}},
            {3, {{5.0, -1.0, -1.0}, {6.0, 1.0, 1.0}}, {}}});
        const auto pairs = broadPhase.computePotentialPairs();
        assert(pairs.size() == 1);
        assert(pairs.front().first == 1 && pairs.front().second == 2);
    }

    {
        collision::AssimpMeshCooker cooker;
        collision::CollisionSurfaceDescription surface;
        surface.source = collision::ModelMeshSource{
            std::filesystem::path(TEST_RESOURCE_DIR) / "models/Cube/Cube.obj", {}};
        surface.localScale = {2.0, 1.0, 0.5};
        const auto mesh = cooker.cook(surface);
        assert(mesh);
        assert(!mesh->vertices.empty());
        assert(!mesh->triangles.empty());
        assert(mesh->boundingRadius > 0.0);
        assert(mesh->localBounds.minimum.allFinite());
        assert(mesh->localBounds.maximum.allFinite());
        assert(cooker.cook(surface) == mesh);
    }

    {
        collision::AssimpMeshCooker cooker;
        collision::CollisionSurfaceDescription surface;
        surface.source = collision::ModelMeshSource{
            std::filesystem::path(TEST_RESOURCE_DIR) / "models/CubSat6U.obj", {}};
        const auto mesh = cooker.cook(surface);
        assert(mesh);
        assert(mesh->vertices.size() < 4096);
        assert(!mesh->triangles.empty());
    }

    {
        collision::AssimpMeshCooker cooker;
        collision::CollisionSurfaceDescription surface;
        surface.source = collision::ModelMeshSource{
            std::filesystem::path(TEST_RESOURCE_DIR) / "models/Cube/Cube.obj", {}};
        const auto cube = cooker.cook(surface);
        collision::ConvexHullCollisionDetector detector;
        detector.registerGeometry({1, cube, {}});
        detector.registerGeometry({2, cube, {}});

        SimulationBody first;
        first.id = 1;
        first.mass = 1.0;
        first.state.postition = {-1.2, 0.0, 0.0};
        SimulationBody second;
        second.id = 2;
        second.mass = 1.0;
        second.state.postition = {1.2, 0.0, 0.0};
        assert(cube->boundingRadius * 2.0 >
               (second.state.postition - first.state.postition).norm());
        assert(detector.detectOverlaps({first, second}, 0.1).empty());

        first.state.postition.x() = -0.9;
        second.state.postition.x() = 0.9;
        const auto contacts = detector.detectOverlaps({first, second}, 0.1);
        assert(contacts.size() == 1);
        assert(contacts.front().separationDirection.x() > 0.9);
        assert(contacts.front().contacts.front().penetrationDepth > 0.0);
    }

    {
        namespace pt = boost::property_tree;
        const std::filesystem::path settingsRoot =
            std::filesystem::path(TEST_RESOURCE_DIR) / "settings";
        pt::ptree bodyList;
        pt::read_json((settingsRoot / "BodiesList.json").string(), bodyList);
        collision::AssimpMeshCooker cooker;
        collision::BoundingSphereCollisionDetector detector;
        std::vector<SimulationBody> configuredBodies;
        BodyId configuredBodyId = 1;
        for (const auto &bodyEntry : bodyList.get_child("bodies"))
        {
            const std::filesystem::path settingsPath =
                settingsRoot / bodyEntry.second.get<std::string>("jsonPath");
            pt::ptree bodySettings;
            pt::read_json(settingsPath.string(), bodySettings);

            Eigen::Vector3d scale;
            auto scaleValue = bodySettings.get_child("scale").begin();
            for (Eigen::Index index = 0; index < 3; ++index, ++scaleValue)
                scale[index] = scaleValue->second.get_value<double>();

            collision::CollisionSurfaceDescription surface;
            surface.localScale = scale;
            surface.source = collision::ModelMeshSource{
                (settingsPath.parent_path() /
                 bodySettings.get<std::string>("modelPath"))
                    .lexically_normal(),
                {}};
            const auto mesh = cooker.cook(surface);
            assert(mesh && mesh->boundingRadius > 0.0);
            detector.registerGeometry(
                {configuredBodyId, mesh, surface.material});

            SimulationBody body;
            body.id = configuredBodyId++;
            body.mass = bodySettings.get<double>("mass");
            const auto readVector = [&bodySettings](const char *key) {
                Eigen::Vector3d result;
                auto value = bodySettings.get_child(key).begin();
                for (Eigen::Index index = 0; index < 3; ++index, ++value)
                    result[index] = value->second.get_value<double>();
                return result;
            };
            body.state.postition = readVector("position");
            body.state.velocity = readVector("velocity");
            configuredBodies.push_back(body);
        }
        const auto initialOverlaps = detector.detectOverlaps(configuredBodies, 1.0);
        for (const auto &overlap : initialOverlaps)
            std::cerr << "Unexpected initial collision: " << overlap.firstBody
                      << " / " << overlap.secondBody << '\n';
        assert(initialOverlaps.empty());
    }

    {
        auto cooker = std::make_unique<UnitBoxMeshCooker>();
        auto detector =
            std::make_unique<collision::BoundingSphereCollisionDetector>();
        collision::CollisionPipeline pipeline(std::move(cooker),
                                              std::move(detector));

        collision::CollisionSurfaceDescription surface;
        surface.localScale = Eigen::Vector3d::Ones();
        surface.material.restitution = 1.0;
        surface.material.friction = 0.0;
        pipeline.registerSurface(1, surface);
        pipeline.registerSurface(2, surface);

        SimulationBody first;
        first.id = 1;
        first.mass = 1.0;
        first.state.postition = {-0.75, 0.0, 0.0};
        first.state.velocity = {1.0, 0.0, 0.0};
        SimulationBody second;
        second.id = 2;
        second.mass = 1.0;
        second.state.postition = {0.75, 0.0, 0.0};
        second.state.velocity = {-1.0, 0.0, 0.0};

        const auto overlapForces =
            pipeline.computeForces({first, second}, 0.1);
        assert(overlapForces.size() == 2);
        assert(overlapForces[0].bodyId == 1);
        assert(overlapForces[1].bodyId == 2);
        assert(overlapForces[0].force.x() < 0.0);
        assert(overlapForces[1].force.x() > 0.0);
        assert((overlapForces[0].force + overlapForces[1].force).norm() < 1.0e-12);

        first.state.postition = {-3.0, 0.0, 0.0};
        second.state.postition = {3.0, 0.0, 0.0};
        first.state.velocity = {4.0, 0.0, 0.0};
        second.state.velocity = {-4.0, 0.0, 0.0};
        const auto sweptForces = pipeline.computeForces({first, second}, 1.0);
        assert(sweptForces.size() == 2);

        first.state.velocity.setZero();
        second.state.velocity.setZero();
        const auto separatedForces =
            pipeline.computeForces({first, second}, 0.1);
        assert(separatedForces.empty());
    }

    {
        World collisionWorld;
        BodyState firstState;
        firstState.postition = {-0.75, 0.0, 0.0};
        firstState.velocity = {1.0, 0.0, 0.0};
        BodyState secondState;
        secondState.postition = {0.75, 0.0, 0.0};
        secondState.velocity = {-1.0, 0.0, 0.0};
        const BodyId firstId = collisionWorld.addBody(1.0, firstState);
        const BodyId secondId = collisionWorld.addBody(1.0, secondState);

        auto pipeline = std::make_unique<collision::CollisionPipeline>(
            std::make_unique<UnitBoxMeshCooker>(),
            std::make_unique<collision::BoundingSphereCollisionDetector>());
        collision::CollisionSurfaceDescription surface;
        surface.material.restitution = 1.0;
        surface.material.friction = 0.0;
        pipeline->registerSurface(firstId, surface);
        pipeline->registerSurface(secondId, surface);
        collisionWorld.setCollisionPipeline(std::move(pipeline));
        collisionWorld.StartSimulations();
        std::this_thread::sleep_for(std::chrono::milliseconds(40));

        const auto snapshot = collisionWorld.snapshot();
        assert(snapshot->size() == 2);
        assert((*snapshot)[0].state.velocity.x() < 0.0);
        assert((*snapshot)[1].state.velocity.x() > 0.0);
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
