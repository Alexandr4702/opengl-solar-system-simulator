#include "collision_pipeline.h"

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace collision
{
CollisionPipeline::CollisionPipeline(
    std::unique_ptr<IMeshCooker> meshCooker,
    std::unique_ptr<ICollisionDetector> detector)
    : _meshCooker(std::move(meshCooker)), _detector(std::move(detector))
{
}

void CollisionPipeline::registerSurface(
    BodyId bodyId, CollisionSurfaceDescription surface)
{
    if (bodyId == 0)
        throw std::invalid_argument("Collision surface requires a valid BodyId");
    if (std::any_of(_surfaces.begin(), _surfaces.end(),
                    [bodyId](const RegisteredSurface &entry) {
                        return entry.bodyId == bodyId;
                    }))
        throw std::logic_error("Collision surface is already registered");

    _surfaces.push_back({bodyId, std::move(surface)});
    cookAndRegister(_surfaces.back());
}

void CollisionPipeline::unregisterBody(BodyId bodyId)
{
    if (_detector)
        _detector->unregisterBody(bodyId);
    _surfaces.erase(
        std::remove_if(_surfaces.begin(), _surfaces.end(),
                       [bodyId](const RegisteredSurface &entry) {
                           return entry.bodyId == bodyId;
                       }),
        _surfaces.end());
}

std::vector<BodyForce> CollisionPipeline::computeForces(
    const std::vector<SimulationBody> &bodies, double stepDt)
{
    if (!_detector)
        return {};

    const std::vector<OverlapRegion> overlaps =
        _detector->detectOverlaps(bodies, stepDt);

    // TODO: turn overlap volumes/manifolds into equal and opposite forces.
    (void)overlaps;
    return {};
}

std::size_t CollisionPipeline::registeredSurfaceCount() const noexcept
{
    return _surfaces.size();
}

void CollisionPipeline::cookAndRegister(const RegisteredSurface &surface)
{
    if (!_meshCooker || !_detector)
        return; // TODO: install concrete mesh cooker and collision detector.

    CookedTriangleMeshPtr mesh = _meshCooker->cook(surface.description);
    if (!mesh)
        throw std::runtime_error("Mesh cooker returned no collision mesh");
    _detector->registerGeometry(
        {surface.bodyId, std::move(mesh), surface.description.material});
}
} // namespace collision
