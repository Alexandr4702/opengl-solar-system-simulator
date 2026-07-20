#include "simple_collision.h"

#include <assimp/Importer.hpp>
#include <assimp/postprocess.h>
#include <assimp/scene.h>
#include <LinearMath/btConvexHullComputer.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <iomanip>
#include <limits>
#include <mutex>
#include <sstream>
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

void buildConvexHull(CookedTriangleMesh &mesh)
{
    if (mesh.vertices.size() < 4)
        throw std::runtime_error("Collision mesh needs at least four vertices");

    btConvexHullComputer hull;
    hull.compute(mesh.vertices.front().data(), sizeof(Eigen::Vector3d),
                 static_cast<int>(mesh.vertices.size()), 0.0, 0.0);
    if (hull.vertices.size() < 4 || hull.faces.size() == 0)
        throw std::runtime_error("Unable to construct a 3D convex collision hull");

    std::vector<Eigen::Vector3d> hullVertices;
    hullVertices.reserve(static_cast<std::size_t>(hull.vertices.size()));
    for (int index = 0; index < hull.vertices.size(); ++index)
    {
        const btVector3 &vertex = hull.vertices[index];
        hullVertices.emplace_back(vertex.x(), vertex.y(), vertex.z());
    }

    std::vector<TriangleIndex> hullTriangles;
    for (int faceIndex = 0; faceIndex < hull.faces.size(); ++faceIndex)
    {
        const btConvexHullComputer::Edge *firstEdge =
            &hull.edges[hull.faces[faceIndex]];
        const btConvexHullComputer::Edge *edge = firstEdge;
        std::vector<std::uint32_t> faceVertices;
        do
        {
            faceVertices.push_back(
                static_cast<std::uint32_t>(edge->getSourceVertex()));
            edge = edge->getNextEdgeOfFace();
        } while (edge != firstEdge);

        for (std::size_t index = 1; index + 1 < faceVertices.size(); ++index)
            hullTriangles.push_back(
                {faceVertices[0], faceVertices[index], faceVertices[index + 1]});
    }
    if (hullTriangles.empty())
        throw std::runtime_error("Convex collision hull contains no faces");

    mesh.vertices = std::move(hullVertices);
    mesh.triangles = std::move(hullTriangles);
}

std::pair<double, Eigen::Vector3d> sphereAt(
    const SimulationBody &body, const CookedTriangleMesh &mesh)
{
    const Eigen::Vector3d localCenter =
        0.5 * (mesh.localBounds.minimum + mesh.localBounds.maximum);
    return {mesh.boundingRadius,
            body.state.postition + body.state.orientation * localCenter};
}

struct SupportPoint
{
    Eigen::Vector3d minkowski = Eigen::Vector3d::Zero();
    Eigen::Vector3d first = Eigen::Vector3d::Zero();
    Eigen::Vector3d second = Eigen::Vector3d::Zero();
};

Eigen::Vector3d furthestPoint(const SimulationBody &body,
                              const CookedTriangleMesh &mesh,
                              const Eigen::Vector3d &worldDirection)
{
    const Eigen::Vector3d localDirection =
        body.state.orientation.conjugate() * worldDirection;
    const auto vertex = std::max_element(
        mesh.vertices.begin(), mesh.vertices.end(),
        [&localDirection](const Eigen::Vector3d &first,
                          const Eigen::Vector3d &second) {
            return first.dot(localDirection) < second.dot(localDirection);
        });
    return body.state.postition + body.state.orientation * *vertex;
}

SupportPoint support(const SimulationBody &first, const CookedTriangleMesh &firstMesh,
                     const SimulationBody &second, const CookedTriangleMesh &secondMesh,
                     const Eigen::Vector3d &direction)
{
    SupportPoint result;
    result.first = furthestPoint(first, firstMesh, direction);
    result.second = furthestPoint(second, secondMesh, -direction);
    result.minkowski = result.first - result.second;
    return result;
}

Eigen::Vector3d perpendicularToward(const Eigen::Vector3d &edge,
                                    const Eigen::Vector3d &toward)
{
    Eigen::Vector3d direction = edge.cross(toward).cross(edge);
    if (direction.squaredNorm() > 1.0e-20)
        return direction;
    direction = edge.unitOrthogonal();
    return direction.dot(toward) < 0.0 ? -direction : direction;
}

bool updateSimplex(std::vector<SupportPoint> &simplex, Eigen::Vector3d &direction)
{
    const SupportPoint a = simplex.back();
    const Eigen::Vector3d ao = -a.minkowski;
    if (simplex.size() == 2)
    {
        const SupportPoint b = simplex.front();
        const Eigen::Vector3d ab = b.minkowski - a.minkowski;
        if (ab.dot(ao) > 0.0)
        {
            simplex = {b, a};
            direction = perpendicularToward(ab, ao);
        }
        else
        {
            simplex = {a};
            direction = ao;
        }
        return false;
    }

    if (simplex.size() == 3)
    {
        const SupportPoint b = simplex[1];
        const SupportPoint c = simplex[0];
        const Eigen::Vector3d ab = b.minkowski - a.minkowski;
        const Eigen::Vector3d ac = c.minkowski - a.minkowski;
        const Eigen::Vector3d abc = ab.cross(ac);

        if (abc.cross(ac).dot(ao) > 0.0)
        {
            if (ac.dot(ao) > 0.0)
            {
                simplex = {c, a};
                direction = perpendicularToward(ac, ao);
            }
            else
            {
                simplex = {b, a};
                direction = perpendicularToward(ab, ao);
            }
        }
        else if (ab.cross(abc).dot(ao) > 0.0)
        {
            simplex = {b, a};
            direction = perpendicularToward(ab, ao);
        }
        else if (abc.dot(ao) > 0.0)
        {
            simplex = {c, b, a};
            direction = abc;
        }
        else
        {
            simplex = {b, c, a};
            direction = -abc;
        }
        return false;
    }

    const SupportPoint b = simplex[2];
    const SupportPoint c = simplex[1];
    const SupportPoint d = simplex[0];
    const auto outsideFace = [&ao, &simplex, &direction](
                                 const SupportPoint &aPoint,
                                 const SupportPoint &bPoint,
                                 const SupportPoint &cPoint,
                                 const SupportPoint &opposite) {
        Eigen::Vector3d normal =
            (bPoint.minkowski - aPoint.minkowski)
                .cross(cPoint.minkowski - aPoint.minkowski);
        SupportPoint faceB = bPoint;
        SupportPoint faceC = cPoint;
        if (normal.dot(opposite.minkowski - aPoint.minkowski) > 0.0)
        {
            normal = -normal;
            std::swap(faceB, faceC);
        }
        if (normal.dot(ao) <= 0.0)
            return false;
        simplex = {faceC, faceB, aPoint};
        direction = normal;
        return true;
    };

    if (outsideFace(a, b, c, d) || outsideFace(a, c, d, b) ||
        outsideFace(a, d, b, c))
        return false;
    return true;
}

bool gjk(const SimulationBody &first, const CookedTriangleMesh &firstMesh,
         const SimulationBody &second, const CookedTriangleMesh &secondMesh,
         std::vector<SupportPoint> &simplex)
{
    Eigen::Vector3d direction = second.state.postition - first.state.postition;
    if (direction.squaredNorm() <= 1.0e-20)
        direction = Eigen::Vector3d::UnitX();
    simplex = {support(first, firstMesh, second, secondMesh, direction)};
    direction = -simplex.back().minkowski;

    for (int iteration = 0; iteration < 32; ++iteration)
    {
        if (direction.squaredNorm() <= 1.0e-20)
            return true;
        SupportPoint point = support(first, firstMesh, second, secondMesh, direction);
        if (point.minkowski.dot(direction) <= 1.0e-10)
            return false;
        simplex.push_back(point);
        if (updateSimplex(simplex, direction))
            return true;
    }
    return false;
}

struct EpaFace
{
    std::array<int, 3> indices{};
    Eigen::Vector3d normal = Eigen::Vector3d::UnitX();
    double distance = 0.0;
    bool valid = false;
};

EpaFace makeFace(const std::vector<SupportPoint> &vertices, int first, int second,
                 int third)
{
    EpaFace face{{first, second, third}};
    const Eigen::Vector3d &a = vertices[first].minkowski;
    Eigen::Vector3d normal =
        (vertices[second].minkowski - a).cross(vertices[third].minkowski - a);
    if (normal.squaredNorm() <= 1.0e-20)
        return face;
    normal.normalize();
    double distance = normal.dot(a);
    if (distance < 0.0)
    {
        std::swap(face.indices[1], face.indices[2]);
        normal = -normal;
        distance = -distance;
    }
    face.normal = normal;
    face.distance = distance;
    face.valid = std::isfinite(distance) && normal.allFinite();
    return face;
}

Eigen::Vector3d barycentric(const Eigen::Vector3d &point,
                            const Eigen::Vector3d &a,
                            const Eigen::Vector3d &b,
                            const Eigen::Vector3d &c)
{
    const Eigen::Vector3d v0 = b - a;
    const Eigen::Vector3d v1 = c - a;
    const Eigen::Vector3d v2 = point - a;
    const double d00 = v0.dot(v0);
    const double d01 = v0.dot(v1);
    const double d11 = v1.dot(v1);
    const double d20 = v2.dot(v0);
    const double d21 = v2.dot(v1);
    const double denominator = d00 * d11 - d01 * d01;
    if (std::abs(denominator) <= 1.0e-20)
        return {1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0};
    const double secondWeight = (d11 * d20 - d01 * d21) / denominator;
    const double thirdWeight = (d00 * d21 - d01 * d20) / denominator;
    return {1.0 - secondWeight - thirdWeight, secondWeight, thirdWeight};
}

bool epa(const SimulationBody &first, const CookedTriangleMesh &firstMesh,
         const SimulationBody &second, const CookedTriangleMesh &secondMesh,
         std::vector<SupportPoint> vertices, ContactPoint &contact)
{
    if (vertices.size() != 4)
        return false;
    std::vector<EpaFace> faces;
    const auto appendFace = [&faces, &vertices](int first, int second, int third) {
        EpaFace face = makeFace(vertices, first, second, third);
        if (face.valid)
            faces.push_back(face);
    };
    appendFace(0, 1, 2);
    appendFace(0, 3, 1);
    appendFace(0, 2, 3);
    appendFace(1, 3, 2);

    const auto writeContact = [&vertices, &first, &second, &contact](
                                  const EpaFace &face) {
        if (!face.valid || face.indices[0] < 0 || face.indices[1] < 0 ||
            face.indices[2] < 0 ||
            static_cast<std::size_t>(face.indices[0]) >= vertices.size() ||
            static_cast<std::size_t>(face.indices[1]) >= vertices.size() ||
            static_cast<std::size_t>(face.indices[2]) >= vertices.size())
            return false;

        Eigen::Vector3d normal = face.normal;
        const Eigen::Vector3d centerDirection =
            second.state.postition - first.state.postition;
        if (normal.dot(centerDirection) < 0.0)
            normal = -normal;
        const Eigen::Vector3d projected = face.normal * face.distance;
        const SupportPoint &a = vertices[face.indices[0]];
        const SupportPoint &b = vertices[face.indices[1]];
        const SupportPoint &c = vertices[face.indices[2]];
        Eigen::Vector3d weights = barycentric(
            projected, a.minkowski, b.minkowski, c.minkowski);
        weights = weights.cwiseMax(0.0);
        const double weightSum = weights.sum();
        if (weightSum > 1.0e-12)
            weights /= weightSum;
        else
            weights = Eigen::Vector3d::Constant(1.0 / 3.0);
        const Eigen::Vector3d firstPoint =
            weights.x() * a.first + weights.y() * b.first + weights.z() * c.first;
        const Eigen::Vector3d secondPoint =
            weights.x() * a.second + weights.y() * b.second + weights.z() * c.second;
        contact.worldNormal = normal;
        contact.penetrationDepth = std::max(0.0, face.distance);
        contact.worldPosition = 0.5 * (firstPoint + secondPoint);
        return contact.worldNormal.allFinite() &&
               contact.worldPosition.allFinite() &&
               std::isfinite(contact.penetrationDepth);
    };

    constexpr std::size_t maximumVertices = 64;
    constexpr std::size_t maximumFaces = 128;

    for (int iteration = 0; iteration < 32; ++iteration)
    {
        const auto closest = std::min_element(
            faces.begin(), faces.end(),
            [](const EpaFace &left, const EpaFace &right) {
                return left.distance < right.distance;
            });
        if (closest == faces.end())
            return false;
        const EpaFace closestFace = *closest;
        const SupportPoint next = support(
            first, firstMesh, second, secondMesh, closestFace.normal);
        const double supportDistance = next.minkowski.dot(closestFace.normal);
        if (supportDistance - closestFace.distance <= 1.0e-6)
            return writeContact(closestFace);

        const bool duplicateSupport = std::any_of(
            vertices.begin(), vertices.end(), [&next](const SupportPoint &existing) {
                return (existing.minkowski - next.minkowski).squaredNorm() <= 1.0e-18;
            });
        if (duplicateSupport || vertices.size() >= maximumVertices ||
            faces.size() >= maximumFaces)
            return writeContact(closestFace);

        const int newIndex = static_cast<int>(vertices.size());
        vertices.push_back(next);
        std::vector<std::pair<int, int>> boundary;
        const auto addBoundary = [&boundary](int firstIndex, int secondIndex) {
            const auto reverse = std::find(boundary.begin(), boundary.end(),
                                           std::pair<int, int>{secondIndex, firstIndex});
            if (reverse != boundary.end())
                boundary.erase(reverse);
            else
                boundary.emplace_back(firstIndex, secondIndex);
        };
        faces.erase(
            std::remove_if(faces.begin(), faces.end(),
                           [&vertices, &next, &addBoundary](const EpaFace &face) {
                               const Eigen::Vector3d &facePoint =
                                   vertices[face.indices[0]].minkowski;
                               if (face.normal.dot(next.minkowski - facePoint) <= 1.0e-8)
                                   return false;
                               addBoundary(face.indices[0], face.indices[1]);
                               addBoundary(face.indices[1], face.indices[2]);
                               addBoundary(face.indices[2], face.indices[0]);
                               return true;
                           }),
            faces.end());
        if (faces.size() + boundary.size() > maximumFaces)
            return writeContact(closestFace);
        for (const auto &[edgeFirst, edgeSecond] : boundary)
            appendFace(edgeFirst, edgeSecond, newIndex);
    }
    if (faces.empty())
        return false;
    const auto closest = std::min_element(
        faces.begin(), faces.end(),
        [](const EpaFace &left, const EpaFace &right) {
            return left.distance < right.distance;
        });
    return closest != faces.end() && writeContact(*closest);
}

bool convexContact(const SimulationBody &first, const CookedTriangleMesh &firstMesh,
                   const SimulationBody &second, const CookedTriangleMesh &secondMesh,
                   ContactPoint &contact)
{
    std::vector<SupportPoint> simplex;
    if (!gjk(first, firstMesh, second, secondMesh, simplex))
        return false;
    return epa(first, firstMesh, second, secondMesh, std::move(simplex), contact);
}

std::string cookingCacheKey(const ModelMeshSource &source,
                            const CollisionSurfaceDescription &description)
{
    std::error_code pathError;
    std::filesystem::path normalizedPath =
        std::filesystem::weakly_canonical(source.modelPath, pathError);
    if (pathError)
        normalizedPath = std::filesystem::absolute(source.modelPath).lexically_normal();
    std::ostringstream key;
    key << normalizedPath.generic_string() << '|' << source.meshName
        << std::setprecision(17) << '|'
        << description.localScale.x() << ','
        << description.localScale.y() << ','
        << description.localScale.z() << '|'
        << description.cooking.weldTolerance << '|'
        << description.cooking.rejectNonManifold << '|'
        << description.cooking.rejectSelfIntersections << '|'
        << description.cooking.buildAdjacency << '|'
        << description.cooking.buildAccelerationStructure;
    return key.str();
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

    static std::mutex cacheMutex;
    static std::unordered_map<std::string, std::weak_ptr<const CookedTriangleMesh>> cache;
    const std::string cacheKey = cookingCacheKey(*modelSource, description);
    {
        std::scoped_lock cacheGuard(cacheMutex);
        const auto cached = cache.find(cacheKey);
        if (cached != cache.end())
        {
            if (CookedTriangleMeshPtr mesh = cached->second.lock())
                return mesh;
            cache.erase(cached);
        }
    }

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

    buildConvexHull(*cooked);

    const Eigen::Vector3d center =
        0.5 * (cooked->localBounds.minimum + cooked->localBounds.maximum);
    cooked->centerOfMass = center;
    for (const Eigen::Vector3d &vertex : cooked->vertices)
        cooked->boundingRadius =
            std::max(cooked->boundingRadius, (vertex - center).norm());
    if (!std::isfinite(cooked->boundingRadius) || cooked->boundingRadius <= 0.0)
        throw std::runtime_error("Collision model has a zero or invalid extent");

    {
        std::scoped_lock cacheGuard(cacheMutex);
        cache[cacheKey] = cooked;
    }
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

ConvexHullCollisionDetector::ConvexHullCollisionDetector(
    std::unique_ptr<IBroadPhase> broadPhase)
    : _broadPhase(std::move(broadPhase))
{
    if (!_broadPhase)
        _broadPhase = std::make_unique<SweepAndPruneBroadPhase>();
}

void ConvexHullCollisionDetector::registerGeometry(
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

void ConvexHullCollisionDetector::unregisterBody(BodyId bodyId)
{
    _geometry.erase(bodyId);
    _broadPhase->remove(bodyId);
}

std::vector<OverlapRegion> ConvexHullCollisionDetector::detectOverlaps(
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
        const double firstRadius = firstGeometry.mesh->boundingRadius;
        const double secondRadius = secondGeometry.mesh->boundingRadius;

        const Eigen::Vector3d relativeVelocity =
            second.state.velocity - first.state.velocity;
        ContactPoint contact;
        contact.firstBody = pair.first;
        contact.secondBody = pair.second;

        SimulationBody firstAtContact = first;
        SimulationBody secondAtContact = second;
        bool foundContact = convexContact(firstAtContact, *firstGeometry.mesh,
                                          secondAtContact, *secondGeometry.mesh,
                                          contact);
        if (!foundContact)
        {
            const auto [firstSphereRadius, firstCenter] =
                sphereAt(first, *firstGeometry.mesh);
            const auto [secondSphereRadius, secondCenter] =
                sphereAt(second, *secondGeometry.mesh);
            const Eigen::Vector3d relativeCenter = secondCenter - firstCenter;
            const double combinedRadius = firstSphereRadius + secondSphereRadius;
            const double speedSquared = relativeVelocity.squaredNorm();
            const double centerOffset =
                relativeCenter.squaredNorm() - combinedRadius * combinedRadius;
            double intervalStart = 0.0;
            double intervalEnd = stepDt;
            if (centerOffset > 0.0)
            {
                if (speedSquared <= 1.0e-20)
                    continue;
                const double projection = relativeCenter.dot(relativeVelocity);
                const double discriminant = projection * projection -
                                            speedSquared * centerOffset;
                if (discriminant < 0.0)
                    continue;
                const double root = std::sqrt(discriminant);
                intervalStart = std::max(0.0, (-projection - root) / speedSquared);
                intervalEnd = std::min(stepDt, (-projection + root) / speedSquared);
                if (intervalStart > intervalEnd || intervalEnd < 0.0 ||
                    intervalStart > stepDt)
                    continue;
            }

            const double intervalDuration = intervalEnd - intervalStart;
            const double relativeTravel =
                relativeVelocity.norm() * intervalDuration;
            const double samplingLength =
                0.25 * std::max(1.0e-4, std::min(firstRadius, secondRadius));
            const int sampleCount = std::clamp(
                static_cast<int>(std::ceil(relativeTravel / samplingLength)), 1, 12);
            double previousTime = intervalStart;
            for (int sample = 1; sample <= sampleCount; ++sample)
            {
                const double sampleTime =
                    intervalStart + intervalDuration * static_cast<double>(sample) /
                    static_cast<double>(sampleCount);
                firstAtContact.state.postition =
                    first.state.postition + first.state.velocity * sampleTime;
                secondAtContact.state.postition =
                    second.state.postition + second.state.velocity * sampleTime;
                if (!convexContact(firstAtContact, *firstGeometry.mesh,
                                   secondAtContact, *secondGeometry.mesh, contact))
                {
                    previousTime = sampleTime;
                    continue;
                }

                double lower = previousTime;
                double upper = sampleTime;
                for (int refinement = 0; refinement < 6; ++refinement)
                {
                    const double middle = 0.5 * (lower + upper);
                    SimulationBody firstMiddle = first;
                    SimulationBody secondMiddle = second;
                    firstMiddle.state.postition += first.state.velocity * middle;
                    secondMiddle.state.postition += second.state.velocity * middle;
                    ContactPoint middleContact;
                    if (convexContact(firstMiddle, *firstGeometry.mesh,
                                      secondMiddle, *secondGeometry.mesh,
                                      middleContact))
                    {
                        upper = middle;
                        contact = middleContact;
                        firstAtContact = std::move(firstMiddle);
                        secondAtContact = std::move(secondMiddle);
                    }
                    else
                        lower = middle;
                }
                foundContact = true;
                break;
            }
        }
        if (!foundContact)
            continue;

        OverlapRegion overlap;
        overlap.firstBody = pair.first;
        overlap.secondBody = pair.second;
        overlap.centroid = contact.worldPosition;
        overlap.separationDirection = contact.worldNormal;
        overlap.volume = 0.0;
        overlap.contacts.push_back(contact);
        overlapsFound.push_back(std::move(overlap));
    }
    return overlapsFound;
}
} // namespace collision
