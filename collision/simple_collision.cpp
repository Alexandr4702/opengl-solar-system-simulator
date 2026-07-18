#include "simple_collision.h"

#include <assimp/Importer.hpp>
#include <assimp/postprocess.h>
#include <assimp/scene.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>

namespace collision
{
namespace
{
bool overlaps(const Aabb &first, const Aabb &second)
{
    return first.minimum.x() <= second.maximum.x() &&
           first.maximum.x() >= second.minimum.x() &&
           first.minimum.y() <= second.maximum.y() &&
           first.maximum.y() >= second.minimum.y() &&
           first.minimum.z() <= second.maximum.z() &&
           first.maximum.z() >= second.minimum.z();
}

Eigen::Vector3d transformPoint(const aiMatrix4x4 &matrix, const aiVector3D &point)
{
    const aiVector3D transformed = matrix * point;
    return {transformed.x, transformed.y, transformed.z};
}

void appendSceneMeshes(const aiScene &scene, const aiNode &node,
                       const aiMatrix4x4 &parentTransform,
                       const std::string &requestedMesh,
                       CookedTriangleMesh &result)
{
    const aiMatrix4x4 transform = parentTransform * node.mTransformation;
    for (unsigned int nodeMeshIndex = 0; nodeMeshIndex < node.mNumMeshes; ++nodeMeshIndex)
    {
        const aiMesh &mesh = *scene.mMeshes[node.mMeshes[nodeMeshIndex]];
        if (!requestedMesh.empty() && requestedMesh != mesh.mName.C_Str())
            continue;

        const std::uint32_t vertexOffset =
            static_cast<std::uint32_t>(result.vertices.size());
        result.vertices.reserve(result.vertices.size() + mesh.mNumVertices);
        for (unsigned int vertexIndex = 0; vertexIndex < mesh.mNumVertices; ++vertexIndex)
            result.vertices.push_back(transformPoint(transform, mesh.mVertices[vertexIndex]));

        for (unsigned int faceIndex = 0; faceIndex < mesh.mNumFaces; ++faceIndex)
        {
            const aiFace &face = mesh.mFaces[faceIndex];
            if (face.mNumIndices != 3)
                continue;
            result.triangles.push_back({vertexOffset + face.mIndices[0],
                                        vertexOffset + face.mIndices[1],
                                        vertexOffset + face.mIndices[2]});
        }
    }

    for (unsigned int childIndex = 0; childIndex < node.mNumChildren; ++childIndex)
        appendSceneMeshes(scene, *node.mChildren[childIndex], transform,
                          requestedMesh, result);
}

std::pair<double, Eigen::Vector3d> sphereAt(
    const SimulationBody &body, const CookedTriangleMesh &mesh)
{
    const Eigen::Vector3d localCenter =
        0.5 * (mesh.localBounds.minimum + mesh.localBounds.maximum);
    return {mesh.boundingRadius,
            body.state.postition + body.state.orientation * localCenter};
}
} // namespace

CookedTriangleMeshPtr AssimpMeshCooker::cook(
    const CollisionSurfaceDescription &description)
{
    const auto *modelSource = std::get_if<ModelMeshSource>(&description.source);
    if (!modelSource)
        throw std::invalid_argument(
            "The built-in mesh cooker currently supports modelMesh surfaces only");
    if (modelSource->modelPath.empty())
        throw std::invalid_argument("Collision model path must not be empty");

    Assimp::Importer importer;
    const aiScene *scene = importer.ReadFile(
        modelSource->modelPath.string(),
        aiProcess_Triangulate | aiProcess_JoinIdenticalVertices |
            aiProcess_ValidateDataStructure | aiProcess_SortByPType);
    if (!scene || !scene->mRootNode)
        throw std::runtime_error("Unable to cook collision model '" +
                                 modelSource->modelPath.string() + "': " +
                                 importer.GetErrorString());

    auto cooked = std::make_shared<CookedTriangleMesh>();
    appendSceneMeshes(*scene, *scene->mRootNode, aiMatrix4x4{},
                      modelSource->meshName, *cooked);
    if (cooked->vertices.empty() || cooked->triangles.empty())
        throw std::runtime_error("Collision model contains no selected triangles: " +
                                 modelSource->modelPath.string());

    const Eigen::Vector3d scale = description.localScale;
    if (!scale.allFinite() || scale.cwiseAbs().minCoeff() <= 0.0)
        throw std::invalid_argument("Collision surface scale must be finite and non-zero");

    cooked->localBounds.minimum =
        Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity());
    cooked->localBounds.maximum =
        Eigen::Vector3d::Constant(-std::numeric_limits<double>::infinity());
    for (Eigen::Vector3d &vertex : cooked->vertices)
    {
        vertex = vertex.cwiseProduct(scale);
        if (!vertex.allFinite())
            throw std::runtime_error("Collision model contains non-finite vertices");
        cooked->localBounds.minimum = cooked->localBounds.minimum.cwiseMin(vertex);
        cooked->localBounds.maximum = cooked->localBounds.maximum.cwiseMax(vertex);
    }

    const Eigen::Vector3d center =
        0.5 * (cooked->localBounds.minimum + cooked->localBounds.maximum);
    cooked->centerOfMass = center;
    for (const Eigen::Vector3d &vertex : cooked->vertices)
        cooked->boundingRadius =
            std::max(cooked->boundingRadius, (vertex - center).norm());
    if (!std::isfinite(cooked->boundingRadius) || cooked->boundingRadius <= 0.0)
        throw std::runtime_error("Collision model has a zero or invalid extent");

    return cooked;
}

void SweepAndPruneBroadPhase::rebuild(
    const std::vector<BroadPhaseProxy> &proxies)
{
    _proxies = proxies;
    std::sort(_proxies.begin(), _proxies.end(),
              [](const BroadPhaseProxy &first, const BroadPhaseProxy &second) {
                  if (first.bounds.minimum.x() != second.bounds.minimum.x())
                      return first.bounds.minimum.x() < second.bounds.minimum.x();
                  return first.bodyId < second.bodyId;
              });
}

void SweepAndPruneBroadPhase::update(const BroadPhaseProxy &proxy)
{
    const auto existing = std::find_if(
        _proxies.begin(), _proxies.end(),
        [proxy](const BroadPhaseProxy &candidate) {
            return candidate.bodyId == proxy.bodyId;
        });
    if (existing == _proxies.end())
        _proxies.push_back(proxy);
    else
        *existing = proxy;
    rebuild(_proxies);
}

void SweepAndPruneBroadPhase::remove(BodyId bodyId)
{
    _proxies.erase(
        std::remove_if(_proxies.begin(), _proxies.end(),
                       [bodyId](const BroadPhaseProxy &proxy) {
                           return proxy.bodyId == bodyId;
                       }),
        _proxies.end());
}

std::vector<PotentialPair> SweepAndPruneBroadPhase::computePotentialPairs() const
{
    std::vector<PotentialPair> pairs;
    for (std::size_t firstIndex = 0; firstIndex < _proxies.size(); ++firstIndex)
    {
        const BroadPhaseProxy &first = _proxies[firstIndex];
        for (std::size_t secondIndex = firstIndex + 1;
             secondIndex < _proxies.size(); ++secondIndex)
        {
            const BroadPhaseProxy &second = _proxies[secondIndex];
            if (second.bounds.minimum.x() > first.bounds.maximum.x())
                break;
            if (!overlaps(first.bounds, second.bounds))
                continue;
            pairs.push_back({std::min(first.bodyId, second.bodyId),
                             std::max(first.bodyId, second.bodyId)});
        }
    }
    return pairs;
}

BoundingSphereCollisionDetector::BoundingSphereCollisionDetector(
    std::unique_ptr<IBroadPhase> broadPhase)
    : _broadPhase(std::move(broadPhase))
{
    if (!_broadPhase)
        _broadPhase = std::make_unique<SweepAndPruneBroadPhase>();
}

void BoundingSphereCollisionDetector::registerGeometry(
    CollisionBodyGeometry geometry)
{
    if (geometry.bodyId == 0 || !geometry.mesh ||
        geometry.mesh->boundingRadius <= 0.0)
        throw std::invalid_argument("Collision geometry is incomplete");
    if (!_geometry.emplace(
            geometry.bodyId,
            RegisteredGeometry{std::move(geometry.mesh), geometry.material})
             .second)
        throw std::logic_error("Collision geometry is already registered");
}

void BoundingSphereCollisionDetector::unregisterBody(BodyId bodyId)
{
    _geometry.erase(bodyId);
    _broadPhase->remove(bodyId);
}

std::vector<OverlapRegion> BoundingSphereCollisionDetector::detectOverlaps(
    const std::vector<SimulationBody> &bodies, double stepDt)
{
    std::unordered_map<BodyId, const SimulationBody *> bodyById;
    std::vector<BroadPhaseProxy> proxies;
    proxies.reserve(bodies.size());
    for (const SimulationBody &body : bodies)
    {
        const auto geometry = _geometry.find(body.id);
        if (geometry == _geometry.end())
            continue;
        bodyById.emplace(body.id, &body);
        const auto [radius, center] = sphereAt(body, *geometry->second.mesh);
        const Eigen::Vector3d displacement = body.state.velocity * stepDt;
        BroadPhaseProxy proxy;
        proxy.bodyId = body.id;
        proxy.velocity = body.state.velocity;
        proxy.bounds.minimum =
            center.cwiseMin(center + displacement) - Eigen::Vector3d::Constant(radius);
        proxy.bounds.maximum =
            center.cwiseMax(center + displacement) + Eigen::Vector3d::Constant(radius);
        proxies.push_back(proxy);
    }
    _broadPhase->rebuild(proxies);

    std::vector<OverlapRegion> overlapsFound;
    for (const PotentialPair &pair : _broadPhase->computePotentialPairs())
    {
        const SimulationBody &first = *bodyById.at(pair.first);
        const SimulationBody &second = *bodyById.at(pair.second);
        const RegisteredGeometry &firstGeometry = _geometry.at(pair.first);
        const RegisteredGeometry &secondGeometry = _geometry.at(pair.second);
        const auto [firstRadius, firstCenter] = sphereAt(first, *firstGeometry.mesh);
        const auto [secondRadius, secondCenter] = sphereAt(second, *secondGeometry.mesh);

        const double combinedRadius = firstRadius + secondRadius;
        const Eigen::Vector3d relativePosition = secondCenter - firstCenter;
        const Eigen::Vector3d relativeVelocity =
            second.state.velocity - first.state.velocity;
        const double distance = relativePosition.norm();
        double contactTime = 0.0;
        double penetration = combinedRadius - distance;

        if (penetration < 0.0)
        {
            const double velocitySquared = relativeVelocity.squaredNorm();
            const double positionVelocity = relativePosition.dot(relativeVelocity);
            const double discriminant =
                positionVelocity * positionVelocity -
                velocitySquared *
                    (relativePosition.squaredNorm() - combinedRadius * combinedRadius);
            if (velocitySquared <= 1.0e-18 || positionVelocity >= 0.0 ||
                discriminant < 0.0)
                continue;
            contactTime =
                (-positionVelocity - std::sqrt(discriminant)) / velocitySquared;
            if (contactTime < 0.0 || contactTime > stepDt)
                continue;
            penetration = 0.0;
        }

        const Eigen::Vector3d firstAtContact =
            firstCenter + first.state.velocity * contactTime;
        const Eigen::Vector3d secondAtContact =
            secondCenter + second.state.velocity * contactTime;
        Eigen::Vector3d normal = secondAtContact - firstAtContact;
        if (normal.squaredNorm() <= 1.0e-18)
        {
            if (relativeVelocity.squaredNorm() > 1.0e-18)
                normal = -relativeVelocity.normalized();
            else
                normal = Eigen::Vector3d::UnitX();
        }
        else
            normal.normalize();

        ContactPoint contact;
        contact.firstBody = pair.first;
        contact.secondBody = pair.second;
        contact.worldNormal = normal;
        contact.penetrationDepth = std::max(0.0, penetration);
        contact.worldPosition =
            firstAtContact + normal * (firstRadius - 0.5 * contact.penetrationDepth);

        OverlapRegion overlap;
        overlap.firstBody = pair.first;
        overlap.secondBody = pair.second;
        overlap.centroid = contact.worldPosition;
        overlap.separationDirection = normal;
        overlap.volume = 0.0;
        overlap.contacts.push_back(contact);
        overlapsFound.push_back(std::move(overlap));
    }
    return overlapsFound;
}
} // namespace collision
