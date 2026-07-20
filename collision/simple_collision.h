#ifndef SIMPLE_COLLISION_H
#define SIMPLE_COLLISION_H

#include "broad_phase.h"
#include "collision_detector.h"

#include <memory>
#include <unordered_map>
#include <vector>

namespace collision
{
class AssimpMeshCooker final : public IMeshCooker
{
public:
    CookedTriangleMeshPtr cook(
        const CollisionSurfaceDescription &description) override;
};

class SweepAndPruneBroadPhase final : public IBroadPhase
{
public:
    void rebuild(const std::vector<BroadPhaseProxy> &proxies) override;
    void update(const BroadPhaseProxy &proxy) override;
    void remove(BodyId bodyId) override;
    std::vector<PotentialPair> computePotentialPairs() const override;

private:
    std::vector<BroadPhaseProxy> _proxies;
};

class ConvexHullCollisionDetector final : public ICollisionDetector
{
public:
    explicit ConvexHullCollisionDetector(
        std::unique_ptr<IBroadPhase> broadPhase = {});

    void registerGeometry(CollisionBodyGeometry geometry) override;
    void unregisterBody(BodyId bodyId) override;
    std::vector<OverlapRegion> detectOverlaps(
        const std::vector<SimulationBody> &bodies, double stepDt) override;

private:
    struct RegisteredGeometry
    {
        CookedTriangleMeshPtr mesh;
        ContactMaterial material;
    };

    std::unique_ptr<IBroadPhase> _broadPhase;
    std::unordered_map<BodyId, RegisteredGeometry> _geometry;
};

// Kept as a source-compatible name for callers created before the narrow
// phase switched from bounding spheres to convex hulls.
using BoundingSphereCollisionDetector = ConvexHullCollisionDetector;
} // namespace collision

#endif // SIMPLE_COLLISION_H
