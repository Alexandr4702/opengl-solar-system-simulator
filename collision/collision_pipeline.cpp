#include "collision_pipeline.h"
#include "simple_collision.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <unordered_map>
#include <utility>

namespace collision
{
CollisionPipeline::CollisionPipeline(
    std::unique_ptr<IMeshCooker> meshCooker,
    std::unique_ptr<ICollisionDetector> detector)
    : _meshCooker(std::move(meshCooker)), _detector(std::move(detector))
{
    if (!_meshCooker)
        _meshCooker = std::make_unique<AssimpMeshCooker>();
    if (!_detector)
        _detector = std::make_unique<BoundingSphereCollisionDetector>();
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
    if (!_detector || !std::isfinite(stepDt) || stepDt <= 0.0)
        return {};

    const std::vector<OverlapRegion> overlaps =
        _detector->detectOverlaps(bodies, stepDt);
    if (overlaps.empty())
        return {};

    std::unordered_map<BodyId, const SimulationBody *> bodyById;
    for (const SimulationBody &body : bodies)
        bodyById.emplace(body.id, &body);

    const auto materialFor = [this](BodyId bodyId) -> ContactMaterial {
        const auto surface = std::find_if(
            _surfaces.begin(), _surfaces.end(),
            [bodyId](const RegisteredSurface &candidate) {
                return candidate.bodyId == bodyId;
            });
        return surface == _surfaces.end()
                   ? ContactMaterial{}
                   : surface->description.material;
    };

    std::unordered_map<BodyId, BodyForce> accumulated;
    for (const OverlapRegion &overlap : overlaps)
    {
        const auto firstBody = bodyById.find(overlap.firstBody);
        const auto secondBody = bodyById.find(overlap.secondBody);
        if (firstBody == bodyById.end() || secondBody == bodyById.end())
            continue;

        const SimulationBody &first = *firstBody->second;
        const SimulationBody &second = *secondBody->second;
        if (!std::isfinite(first.mass) || !std::isfinite(second.mass) ||
            first.mass <= std::numeric_limits<double>::min() ||
            second.mass <= std::numeric_limits<double>::min())
            continue;

        Eigen::Vector3d normal = overlap.separationDirection;
        if (!normal.allFinite() || normal.squaredNorm() <= 1.0e-18)
            continue;
        normal.normalize();

        const double penetration = overlap.contacts.empty()
                                       ? 0.0
                                       : std::max(0.0,
                                                  overlap.contacts.front().penetrationDepth);
        const Eigen::Vector3d relativeVelocity =
            second.state.velocity - first.state.velocity;
        const double relativeNormalVelocity = relativeVelocity.dot(normal);
        const double inverseMassSum = 1.0 / first.mass + 1.0 / second.mass;

        const ContactMaterial firstMaterial = materialFor(first.id);
        const ContactMaterial secondMaterial = materialFor(second.id);
        const double restitution = std::clamp(
            std::min(firstMaterial.restitution, secondMaterial.restitution),
            0.0, 1.0);
        const double correctionVelocity =
            0.2 * std::max(0.0, penetration - 1.0e-6) / stepDt;
        const double bounceVelocity =
            relativeNormalVelocity < 0.0
                ? -restitution * relativeNormalVelocity
                : 0.0;
        const double targetNormalVelocity =
            std::max(correctionVelocity, bounceVelocity);
        const double normalImpulse = std::max(
            0.0,
            (targetNormalVelocity - relativeNormalVelocity) / inverseMassSum);
        if (!std::isfinite(normalImpulse) || normalImpulse <= 0.0)
            continue;

        Eigen::Vector3d impulse = normal * normalImpulse;
        const Eigen::Vector3d tangentVelocity =
            relativeVelocity - relativeNormalVelocity * normal;
        if (tangentVelocity.squaredNorm() > 1.0e-18)
        {
            Eigen::Vector3d tangentImpulse = -tangentVelocity / inverseMassSum;
            const double friction = std::sqrt(
                std::max(0.0, firstMaterial.friction) *
                std::max(0.0, secondMaterial.friction));
            const double maximumFrictionImpulse = friction * normalImpulse;
            if (tangentImpulse.norm() > maximumFrictionImpulse)
                tangentImpulse = tangentImpulse.normalized() * maximumFrictionImpulse;
            impulse += tangentImpulse;
        }

        const Eigen::Vector3d contactPoint = overlap.contacts.empty()
                                                 ? overlap.centroid
                                                 : overlap.contacts.front().worldPosition;
        const Eigen::Vector3d forceOnSecond = impulse / stepDt;
        BodyForce &firstForce = accumulated[first.id];
        firstForce.bodyId = first.id;
        firstForce.force -= forceOnSecond;
        firstForce.worldApplicationPoint = contactPoint;
        firstForce.torque +=
            (contactPoint - first.state.postition).cross(-forceOnSecond);

        BodyForce &secondForce = accumulated[second.id];
        secondForce.bodyId = second.id;
        secondForce.force += forceOnSecond;
        secondForce.worldApplicationPoint = contactPoint;
        secondForce.torque +=
            (contactPoint - second.state.postition).cross(forceOnSecond);
    }

    std::vector<BodyForce> forces;
    forces.reserve(accumulated.size());
    for (auto &[bodyId, force] : accumulated)
    {
        (void)bodyId;
        if (force.force.allFinite() && force.torque.allFinite())
            forces.push_back(std::move(force));
    }
    std::sort(forces.begin(), forces.end(),
              [](const BodyForce &first, const BodyForce &second) {
                  return first.bodyId < second.bodyId;
              });
    return forces;
}

std::size_t CollisionPipeline::registeredSurfaceCount() const noexcept
{
    return _surfaces.size();
}

void CollisionPipeline::cookAndRegister(const RegisteredSurface &surface)
{
    CookedTriangleMeshPtr mesh = _meshCooker->cook(surface.description);
    if (!mesh)
        throw std::runtime_error("Mesh cooker returned no collision mesh");
    _detector->registerGeometry(
        {surface.bodyId, std::move(mesh), surface.description.material});
}
} // namespace collision
