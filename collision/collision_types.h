#ifndef COLLISION_TYPES_H
#define COLLISION_TYPES_H

#include "simulation_types.h"

#include <eigen/Eigen/Core>

#include <cstdint>
#include <vector>

namespace collision
{
struct Aabb
{
    Eigen::Vector3d minimum = Eigen::Vector3d::Zero();
    Eigen::Vector3d maximum = Eigen::Vector3d::Zero();
};

struct BroadPhaseProxy
{
    BodyId bodyId = 0;
    Aabb bounds;
    Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
};

struct PotentialPair
{
    BodyId first = 0;
    BodyId second = 0;
};

struct TriangleIndex
{
    std::uint32_t first = 0;
    std::uint32_t second = 0;
    std::uint32_t third = 0;
};

struct ContactMaterial
{
    double restitution = 0.0;
    double friction = 0.5;
};

struct ContactPoint
{
    BodyId firstBody = 0;
    BodyId secondBody = 0;
    Eigen::Vector3d worldPosition = Eigen::Vector3d::Zero();
    Eigen::Vector3d worldNormal = Eigen::Vector3d::UnitZ();
    double penetrationDepth = 0.0;
};

struct OverlapRegion
{
    BodyId firstBody = 0;
    BodyId secondBody = 0;
    double volume = 0.0;
    Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
    Eigen::Vector3d separationDirection = Eigen::Vector3d::UnitZ();
    std::vector<ContactPoint> contacts;
};

struct BodyForce
{
    BodyId bodyId = 0;
    Eigen::Vector3d force = Eigen::Vector3d::Zero();
    Eigen::Vector3d torque = Eigen::Vector3d::Zero();
    Eigen::Vector3d worldApplicationPoint = Eigen::Vector3d::Zero();
};
} // namespace collision

#endif // COLLISION_TYPES_H
