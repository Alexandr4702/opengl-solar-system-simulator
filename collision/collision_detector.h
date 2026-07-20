#ifndef COLLISION_DETECTOR_H
#define COLLISION_DETECTOR_H

#include "mesh_cooking.h"
#include "simulation_types.h"

#include <vector>

namespace collision
{
struct CollisionBodyGeometry
{
    BodyId bodyId = 0;
    CookedTriangleMeshPtr mesh;
    ContactMaterial material;
};

class ICollisionDetector
{
public:
    virtual ~ICollisionDetector() = default;
    virtual void registerGeometry(CollisionBodyGeometry geometry) = 0;
    virtual void unregisterBody(BodyId bodyId) = 0;
    virtual std::vector<OverlapRegion> detectOverlaps(
        const std::vector<SimulationBody> &bodies, double stepDt) = 0;
};
} // namespace collision

#endif // COLLISION_DETECTOR_H
