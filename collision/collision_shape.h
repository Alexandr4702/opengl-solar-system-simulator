#ifndef COLLISION_SHAPE_H
#define COLLISION_SHAPE_H

#include "mesh_cooking.h"

#include <memory>

namespace collision
{
enum class ShapeType
{
    Sphere,
    TriangleMesh
};

class CollisionShape
{
public:
    virtual ~CollisionShape() = default;
    virtual ShapeType type() const noexcept = 0;
    virtual Aabb localBounds() const = 0;
    virtual double boundingRadius() const noexcept = 0;
};

struct SphereShapeDescription
{
    double radius = 0.0;
    ContactMaterial material;
};

struct TriangleMeshShapeDescription
{
    CollisionSurfaceDescription surface;
};

using CollisionShapePtr = std::shared_ptr<const CollisionShape>;
} // namespace collision

#endif // COLLISION_SHAPE_H
