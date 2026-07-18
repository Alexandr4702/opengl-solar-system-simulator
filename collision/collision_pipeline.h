#ifndef COLLISION_PIPELINE_H
#define COLLISION_PIPELINE_H

#include "collision_detector.h"
#include "simulation_types.h"

#include <vector>

namespace collision
{
class ICollisionPipeline
{
public:
    virtual ~ICollisionPipeline() = default;
    virtual void registerSurface(BodyId bodyId, CollisionSurfaceDescription surface) = 0;
    virtual void unregisterBody(BodyId bodyId) = 0;
    virtual std::vector<BodyForce> computeForces(
        const std::vector<SimulationBody> &bodies, double stepDt) = 0;
};

// Pipeline wiring only. Mesh generation, overlap detection and contact-force
// generation are deliberately left as TODO implementations.
class CollisionPipeline final : public ICollisionPipeline
{
public:
    CollisionPipeline(
        std::unique_ptr<IMeshCooker> meshCooker = {},
        std::unique_ptr<ICollisionDetector> detector = {});

    void registerSurface(BodyId bodyId, CollisionSurfaceDescription surface) override;
    void unregisterBody(BodyId bodyId) override;
    std::vector<BodyForce> computeForces(
        const std::vector<SimulationBody> &bodies, double stepDt) override;

    std::size_t registeredSurfaceCount() const noexcept;

private:
    struct RegisteredSurface
    {
        BodyId bodyId = 0;
        CollisionSurfaceDescription description;
    };

    void cookAndRegister(const RegisteredSurface &surface);

    std::unique_ptr<IMeshCooker> _meshCooker;
    std::unique_ptr<ICollisionDetector> _detector;
    std::vector<RegisteredSurface> _surfaces;
};
} // namespace collision

#endif // COLLISION_PIPELINE_H
