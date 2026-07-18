#ifndef COLLISION_MESH_COOKING_H
#define COLLISION_MESH_COOKING_H

#include "surface_description.h"

#include <eigen/Eigen/Core>

#include <array>
#include <memory>
#include <vector>

namespace collision
{
struct TriangleAdjacency
{
    std::array<std::int32_t, 3> neighbours = {-1, -1, -1};
};

class ITriangleAccelerationStructure
{
public:
    virtual ~ITriangleAccelerationStructure() = default;
};

struct CookedTriangleMesh
{
    std::vector<Eigen::Vector3d> vertices;
    std::vector<TriangleIndex> triangles;
    std::vector<TriangleAdjacency> adjacency;
    Aabb localBounds;
    double boundingRadius = 0.0;
    double volume = 0.0;
    Eigen::Vector3d centerOfMass = Eigen::Vector3d::Zero();
    Eigen::Matrix3d inertiaTensor = Eigen::Matrix3d::Zero();
    std::shared_ptr<const ITriangleAccelerationStructure> acceleration;
};

using CookedTriangleMeshPtr = std::shared_ptr<const CookedTriangleMesh>;

class IMeshCooker
{
public:
    virtual ~IMeshCooker() = default;
    virtual CookedTriangleMeshPtr cook(
        const CollisionSurfaceDescription &description) = 0;
};
} // namespace collision

#endif // COLLISION_MESH_COOKING_H
