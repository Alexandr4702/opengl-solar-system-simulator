#ifndef COLLISION_SURFACE_DESCRIPTION_H
#define COLLISION_SURFACE_DESCRIPTION_H

#include "collision_types.h"

#include <eigen/Eigen/Core>

#include <cstddef>
#include <filesystem>
#include <string>
#include <variant>

namespace collision
{
struct ModelMeshSource
{
    std::filesystem::path modelPath;
    std::string meshName;
};

struct SphericalHeightMapSource
{
    std::filesystem::path heightMapPath;
    double baseRadius = 0.0;
    double heightScale = 1.0;
    std::size_t longitudeSamples = 0;
    std::size_t latitudeSamples = 0;
};

struct PlanarHeightMapSource
{
    std::filesystem::path heightMapPath;
    Eigen::Vector2d physicalSize = Eigen::Vector2d::Ones();
    double heightScale = 1.0;
    double bottomLevel = 0.0;
    std::size_t xSamples = 0;
    std::size_t ySamples = 0;
};

using SurfaceSource = std::variant<ModelMeshSource,
                                   SphericalHeightMapSource,
                                   PlanarHeightMapSource>;

struct MeshCookingSettings
{
    double weldTolerance = 1.0e-9;
    bool rejectNonManifold = true;
    bool rejectSelfIntersections = true;
    bool buildAdjacency = true;
    bool buildAccelerationStructure = true;
};

struct CollisionSurfaceDescription
{
    SurfaceSource source;
    Eigen::Vector3d localScale = Eigen::Vector3d::Ones();
    ContactMaterial material;
    MeshCookingSettings cooking;
};
} // namespace collision

#endif // COLLISION_SURFACE_DESCRIPTION_H
