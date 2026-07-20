#ifndef BROAD_PHASE_H
#define BROAD_PHASE_H

#include "collision_types.h"

#include <vector>

namespace collision
{
enum class BroadPhaseKind
{
    LooseOctree,
    BoundingVolumeHierarchy,
    SpatialHash
};

class IBroadPhase
{
public:
    virtual ~IBroadPhase() = default;
    virtual void rebuild(const std::vector<BroadPhaseProxy> &proxies) = 0;
    virtual void update(const BroadPhaseProxy &proxy) = 0;
    virtual void remove(BodyId bodyId) = 0;
    virtual std::vector<PotentialPair> computePotentialPairs() const = 0;
};
} // namespace collision

#endif // BROAD_PHASE_H
