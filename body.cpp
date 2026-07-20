#include "body.h"

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <unordered_map>

namespace pt = boost ::property_tree;
namespace po = boost::program_options;

Body::Body(QOpenGLContext *context) : ctx(context)
{
}

Body::Body(QOpenGLContext *context, std::string filename, std::string objectName) : ctx(context), name(objectName)
{
    pt::ptree settingsTree;
    read_json(filename, settingsTree);

    auto positionIt = settingsTree.find("position");
    auto velocityIt = settingsTree.find("velocity");
    auto quaternionIt = settingsTree.find("quaternion");
    auto angularVelocityIt = settingsTree.find("angularVelocity");
    auto massIt = settingsTree.find("mass");
    auto scaleIt = settingsTree.find("scale");
    auto visualScaleIt = settingsTree.find("visualScale");
    auto castsShadowsIt = settingsTree.find("castsShadows");
    auto modelPathIt = settingsTree.find("modelPath");
    auto roleIt = settingsTree.find("role");

    if (positionIt == settingsTree.not_found() || velocityIt == settingsTree.not_found() ||
        quaternionIt == settingsTree.not_found() || angularVelocityIt == settingsTree.not_found() ||
        massIt == settingsTree.not_found() || scaleIt == settingsTree.not_found() ||
        castsShadowsIt == settingsTree.not_found() || modelPathIt == settingsTree.not_found() ||
        roleIt == settingsTree.not_found())
        throw std::runtime_error("Body configuration is missing required fields: " + filename);

    const std::string roleName = roleIt->second.get_value<std::string>();
    if (roleName == "star")
        role = Role::Star;
    else if (roleName == "planet")
        role = Role::Planet;
    else if (roleName == "naturalSatellite")
        role = Role::NaturalSatellite;
    else if (roleName == "spacecraft")
        role = Role::Spacecraft;
    else
        throw std::runtime_error("Unknown body role '" + roleName + "' in " + filename);

    const auto requireArraySize = [&filename](const pt::ptree &values, std::size_t expected,
                                               const char *field) {
        if (values.size() != expected)
            throw std::runtime_error("Invalid " + std::string(field) + " in " + filename);
    };
    requireArraySize(positionIt->second, 3, "position");
    requireArraySize(velocityIt->second, 3, "velocity");
    requireArraySize(quaternionIt->second, 4, "quaternion");
    requireArraySize(angularVelocityIt->second, 3, "angularVelocity");
    requireArraySize(scaleIt->second, 3, "scale");
    if (visualScaleIt != settingsTree.not_found())
        requireArraySize(visualScaleIt->second, 3, "visualScale");

    m_KinematicParametrs.postition[0] = std::next(positionIt->second.begin(), 0)->second.get_value<double>();
    m_KinematicParametrs.postition[1] = std::next(positionIt->second.begin(), 1)->second.get_value<double>();
    m_KinematicParametrs.postition[2] = std::next(positionIt->second.begin(), 2)->second.get_value<double>();

    m_KinematicParametrs.velocity[0] = std::next(velocityIt->second.begin(), 0)->second.get_value<double>();
    m_KinematicParametrs.velocity[1] = std::next(velocityIt->second.begin(), 1)->second.get_value<double>();
    m_KinematicParametrs.velocity[2] = std::next(velocityIt->second.begin(), 2)->second.get_value<double>();

    m_KinematicParametrs.orientation.w() = std::next(quaternionIt->second.begin(), 0)->second.get_value<double>();
    m_KinematicParametrs.orientation.x() = std::next(quaternionIt->second.begin(), 1)->second.get_value<double>();
    m_KinematicParametrs.orientation.y() = std::next(quaternionIt->second.begin(), 2)->second.get_value<double>();
    m_KinematicParametrs.orientation.z() = std::next(quaternionIt->second.begin(), 3)->second.get_value<double>();
    if (!m_KinematicParametrs.orientation.coeffs().allFinite() ||
        m_KinematicParametrs.orientation.norm() <= 0.0)
        throw std::runtime_error("Invalid quaternion in " + filename);
    m_KinematicParametrs.orientation.normalize();

    m_KinematicParametrs.angularVelocity[0] = std::next(angularVelocityIt->second.begin(), 0)->second.get_value<double>();
    m_KinematicParametrs.angularVelocity[1] = std::next(angularVelocityIt->second.begin(), 1)->second.get_value<double>();
    m_KinematicParametrs.angularVelocity[2] = std::next(angularVelocityIt->second.begin(), 2)->second.get_value<double>();

    Eigen::Vector3d physicalScale;
    physicalScale[0] = std::next(scaleIt->second.begin(), 0)->second.get_value<double>();
    physicalScale[1] = std::next(scaleIt->second.begin(), 1)->second.get_value<double>();
    physicalScale[2] = std::next(scaleIt->second.begin(), 2)->second.get_value<double>();
    scale = physicalScale;

    if (visualScaleIt != settingsTree.not_found())
    {
        scale[0] = std::next(visualScaleIt->second.begin(), 0)->second.get_value<double>();
        scale[1] = std::next(visualScaleIt->second.begin(), 1)->second.get_value<double>();
        scale[2] = std::next(visualScaleIt->second.begin(), 2)->second.get_value<double>();
    }

    mass = massIt->second.get_value<double>();
    if (!std::isfinite(mass) || mass <= 0.0)
        throw std::runtime_error("Body mass must be finite and positive in " + filename);

    m_castsShadows = castsShadowsIt->second.get_value<int>();

    const std::filesystem::path bodyConfigPath(filename);
    const std::filesystem::path modelPath =
        (bodyConfigPath.parent_path() / modelPathIt->second.data()).lexically_normal();

    collisionSurface.localScale = physicalScale;
    collisionSurface.source = collision::ModelMeshSource{modelPath, {}};
    if (const auto collisionConfig = settingsTree.get_child_optional("collision"))
    {
        collisionSurface.material.friction =
            collisionConfig->get("material.friction", collisionSurface.material.friction);
        collisionSurface.material.restitution =
            collisionConfig->get("material.restitution", collisionSurface.material.restitution);
        collisionSurface.cooking.weldTolerance =
            collisionConfig->get("cooking.weldTolerance", collisionSurface.cooking.weldTolerance);
        collisionSurface.cooking.rejectNonManifold =
            collisionConfig->get("cooking.rejectNonManifold", true);
        collisionSurface.cooking.rejectSelfIntersections =
            collisionConfig->get("cooking.rejectSelfIntersections", true);

        if (const auto surface = collisionConfig->get_child_optional("surface"))
        {
            const std::string sourceType = surface->get("type", "modelMesh");
            const auto resolveAsset = [&bodyConfigPath](const std::string &path) {
                return (bodyConfigPath.parent_path() / path).lexically_normal();
            };

            if (sourceType == "modelMesh")
            {
                const std::filesystem::path collisionModelPath = surface->get_optional<std::string>("path")
                    ? resolveAsset(surface->get<std::string>("path"))
                    : modelPath;
                collisionSurface.source = collision::ModelMeshSource{
                    collisionModelPath, surface->get("meshName", std::string{})};
            }
            else if (sourceType == "sphericalHeightMap")
            {
                collisionSurface.source = collision::SphericalHeightMapSource{
                    resolveAsset(surface->get<std::string>("path")),
                    surface->get<double>("baseRadius"),
                    surface->get("heightScale", 1.0),
                    surface->get("longitudeSamples", std::size_t{0}),
                    surface->get("latitudeSamples", std::size_t{0})};
            }
            else if (sourceType == "planarHeightMap")
            {
                Eigen::Vector2d physicalSize = Eigen::Vector2d::Ones();
                if (const auto size = surface->get_child_optional("physicalSize");
                    size && size->size() == 2)
                {
                    physicalSize.x() = size->begin()->second.get_value<double>();
                    physicalSize.y() = std::next(size->begin())->second.get_value<double>();
                }
                collisionSurface.source = collision::PlanarHeightMapSource{
                    resolveAsset(surface->get<std::string>("path")),
                    physicalSize,
                    surface->get("heightScale", 1.0),
                    surface->get("bottomLevel", 0.0),
                    surface->get("xSamples", std::size_t{0}),
                    surface->get("ySamples", std::size_t{0})};
            }
            else
            {
                throw std::runtime_error("Unknown collision surface type '" +
                                         sourceType + "' in " + filename);
            }
        }
    }

    if (!ImportModel(modelPath.string()))
        throw std::runtime_error("Unable to import model: " + modelPath.string());
}

Body::Body(Body &&body) noexcept
{
    mass = body.mass;
    m_J = std::move(body.m_J);
    scale = std::move(body.scale);
    m_KinematicParametrs = std::move(body.m_KinematicParametrs);
    m_renderModel = std::move(body.m_renderModel);
    m_castsShadows = body.m_castsShadows;
    role = body.role;
    collisionSurface = std::move(body.collisionSurface);
    name = std::move(body.name);

    ctx = body.ctx;
    body.ctx = nullptr;
}

Body &Body::operator=(Body &&body) noexcept
{
    mass = body.mass;
    m_J = std::move(body.m_J);
    scale = std::move(body.scale);
    m_KinematicParametrs = std::move(body.m_KinematicParametrs);
    m_renderModel = std::move(body.m_renderModel);
    m_castsShadows = body.m_castsShadows;
    role = body.role;
    collisionSurface = std::move(body.collisionSurface);
    name = std::move(body.name);

    ctx = body.ctx;
    body.ctx = nullptr;
    return *this;
}

Body::~Body()
{
}

void Body::draw(QOpenGLShaderProgram &program, RenderType type, double distanceScale, double bodyScale)
{
    draw(program, getBodyKinematicParametrs(), type, distanceScale, bodyScale);
}

void Body::draw(QOpenGLShaderProgram &program, const BodyKinematicParametrs &state,
                RenderType type, double distanceScale, double bodyScale)
{
    if (!m_castsShadows && type == RenderType::SHADOW)
        return;

    if (type == RenderType::NORMAL)
        program.setUniformValue("isLightSource", role == Role::Star);

    Eigen::Matrix4f m_matrix = getBodyMatrix(state, distanceScale, bodyScale).transpose();
    QMatrix4x4 m_matrixQt(m_matrix.data());
    program.setUniformValue("world_matrix", m_matrixQt);

    if (m_renderModel)
    {
        for (const auto &mesh : m_renderModel->meshes)
            mesh->draw(program);
    }
}

void Body::update()
{
    std::scoped_lock guard(m_mtx);
}

void Body::setBodyPosition(Eigen::Vector3d &pos)
{
    std::scoped_lock guard(m_mtx);
    m_KinematicParametrs.postition = pos;
}

void Body::setBodyPosition(Eigen::Vector3d &&pos)
{
    std::scoped_lock guard(m_mtx);
    m_KinematicParametrs.postition = pos;
}

void Body::translateBody(Eigen::Vector3d &translation)
{
    std::scoped_lock guard(m_mtx);
    m_KinematicParametrs.postition += translation;
}

void Body::setBodyRotation(Eigen::Quaterniond &q)
{
    std::scoped_lock guard(m_mtx);
    m_KinematicParametrs.orientation = q;
}

void Body::rotateBody(Eigen::Quaterniond &q)
{
    std::scoped_lock guard(m_mtx);
    m_KinematicParametrs.orientation = q * m_KinematicParametrs.orientation;
}

void Body::setBodyScale(Eigen::Vector3d &scale)
{
    std::scoped_lock guard(m_mtx);
    this->scale = scale;
}

void Body::setBodyScale(Eigen::Vector3d &&scale)
{
    std::scoped_lock guard(m_mtx);
    this->scale = scale;
}

Eigen::Vector3d Body::getBodyPosition() const
{
    std::scoped_lock guard(m_mtx);
    return m_KinematicParametrs.postition;
}

Eigen::Vector3d Body::getBodyTranslationMetr() const
{
    std::scoped_lock guard(m_mtx);
    Eigen::Vector3d ret(m_KinematicParametrs.postition);
    return ret * positionToMetr;
}

Body::BodyKinematicParametrs Body::getBodyKinematicParametrs() const
{
    std::scoped_lock guard(m_mtx);
    return m_KinematicParametrs;
}

void Body::setBodyKinematicParametrs(const BodyKinematicParametrs &param)
{
    std::scoped_lock guard(m_mtx);
    m_KinematicParametrs = param;
}

void Body::setBodyKinematicParametrs(BodyKinematicParametrs &&param)
{
    std::scoped_lock guard(m_mtx);
    m_KinematicParametrs = std::move(param);
}

Eigen::Matrix4f Body::getBodyMatrix(double distanceScale, double bodyScale) const
{
    std::scoped_lock guard(m_mtx);
    return getBodyMatrix(m_KinematicParametrs, distanceScale, bodyScale);
}

Eigen::Matrix4f Body::getBodyMatrix(const BodyKinematicParametrs &state,
                                    double distanceScale, double bodyScale) const
{
    Eigen::Affine3d bodyMatrix;
    bodyMatrix.setIdentity();
    bodyMatrix.translate(state.postition * distanceScale);
    bodyMatrix.rotate(state.orientation);
    bodyMatrix.scale(scale * bodyScale);

    return bodyMatrix.matrix().cast<float>();
}

double Body::getRenderBoundingRadius(double bodyScale) const
{
    std::scoped_lock guard(m_mtx);
    const double modelRadius = m_renderModel ? m_renderModel->boundingRadius : 0.0;
    return modelRadius * scale.cwiseAbs().maxCoeff() * std::abs(bodyScale);
}

bool Body::ImportModel(std::string pFile)
{
    static std::mutex cacheMutex;
    static std::unordered_map<std::string, std::weak_ptr<RenderModelData>> cache;

    Assimp::Importer importer;
    std::error_code pathError;
    std::filesystem::path path_to_file = std::filesystem::weakly_canonical(pFile, pathError);
    if (pathError)
        path_to_file = std::filesystem::absolute(pFile).lexically_normal();
    const std::string cacheKey =
        std::to_string(reinterpret_cast<std::uintptr_t>(ctx)) + "|" +
        path_to_file.generic_string();
    {
        std::scoped_lock cacheGuard(cacheMutex);
        const auto cached = cache.find(cacheKey);
        if (cached != cache.end())
        {
            if (std::shared_ptr<RenderModelData> model = cached->second.lock())
            {
                m_renderModel = std::move(model);
                return true;
            }
            cache.erase(cached);
        }
    }

    auto renderModel = std::make_shared<RenderModelData>();

    std::vector<std::shared_ptr<Material>> materials;

    const aiScene *scene_ = importer.ReadFile(pFile,
                                              aiProcess_Triangulate |
                                                  aiProcess_GenSmoothNormals |
                                                  aiProcess_OptimizeMeshes |
                                                  aiProcess_JoinIdenticalVertices |
                                                  aiProcess_OptimizeGraph |
                                                  aiProcess_SortByPType);

    if (!scene_)
    {
        std::cerr << importer.GetErrorString() << "\n";
        return false;
    }

    for (uint32_t i = 0; i < (scene_->mNumMaterials); i++)
    {
        materials.push_back(std::make_shared<Material>(ctx,
                                                       scene_->mMaterials[i],
                                                       scene_,
                                                       path_to_file.parent_path().string()));
    }

    if (materials.size() == 0)
    {
        std::cerr << "Unable to load textures\n";
        return false;
    }

    for (uint16_t k = 0; k < scene_->mNumMeshes; k++)
    {
        auto mesh = std::make_shared<Mesh>(ctx);
        int32_t materialIndex = scene_->mMeshes[k]->mMaterialIndex;
        mesh->m_mat = materials[materialIndex];

        unsigned int texture_index = 0;
        // uint32_t matIndex = std::get<3> (materials[scene_->mMeshes[k]->mMaterialIndex - 1]);

        for (uint32_t i = 0; i < scene_->mMeshes[k]->mNumVertices; i++)
        {
            Mesh::VertexData vertex;
            vertex.position = Eigen::Vector3f(
                scene_->mMeshes[k]->mVertices[i].x,
                scene_->mMeshes[k]->mVertices[i].y,
                scene_->mMeshes[k]->mVertices[i].z);

            if (scene_->mMeshes[k]->mTextureCoords[texture_index] != nullptr)
            {
                vertex.colorTextCoord = Eigen::Vector2f(
                    scene_->mMeshes[k]->mTextureCoords[texture_index][i].x,
                    scene_->mMeshes[k]->mTextureCoords[texture_index][i].y);
            }

            vertex.normal = Eigen::Vector3f(
                scene_->mMeshes[k]->mNormals[i].x,
                scene_->mMeshes[k]->mNormals[i].y,
                scene_->mMeshes[k]->mNormals[i].z);
            renderModel->boundingRadius = std::max(
                renderModel->boundingRadius, static_cast<double>(vertex.position.norm()));
            mesh->m_vertices.push_back(vertex);
        }

        for (uint32_t i = 0; i < scene_->mMeshes[k]->mNumFaces; i++)
        {
            for (uint32_t j = 0; j < scene_->mMeshes[k]->mFaces[i].mNumIndices; j++)
            {
                mesh->m_indices.push_back(scene_->mMeshes[k]->mFaces[i].mIndices[j]);
            }
        }

        mesh->m_arrayBuf->bind();
        mesh->m_arrayBuf->allocate(mesh->m_vertices.data(), mesh->m_vertices.size() * sizeof(mesh->m_vertices[0]));

        mesh->m_indexBuf->bind();
        mesh->m_indexBuf->allocate(mesh->m_indices.data(), mesh->m_indices.size() * sizeof(mesh->m_indices[0]));

        renderModel->meshes.push_back(std::move(mesh));
    }

    if (renderModel->meshes.empty())
        return false;
    m_renderModel = renderModel;
    {
        std::scoped_lock cacheGuard(cacheMutex);
        cache[cacheKey] = std::move(renderModel);
    }
    return true;
}

bool Body::ImportTestModel()
{
    Mesh mesh(ctx);

    std::vector<Mesh::VertexData> cubeVertices = {
        {{-1.0f, -1.0f, 1.0f}, {0.0f, 0.0f}},
        {{1.0f, -1.0f, 1.0f}, {0.33f, 0.0f}},
        {{-1.0f, 1.0f, 1.0f}, {0.0f, 0.5f}},
        {{1.0f, 1.0f, 1.0f}, {0.33f, 0.5f}},

        {{1.0f, -1.0f, 1.0f}, {0.0f, 0.5f}},
        {{1.0f, -1.0f, -1.0f}, {0.33f, 0.5f}},
        {{1.0f, 1.0f, 1.0f}, {0.0f, 1.0f}},
        {{1.0f, 1.0f, -1.0f}, {0.33f, 1.0f}},

        {{1.0f, -1.0f, -1.0f}, {0.66f, 0.5f}},
        {{-1.0f, -1.0f, -1.0f}, {1.0f, 0.5f}},
        {{1.0f, 1.0f, -1.0f}, {0.66f, 1.0f}},
        {{-1.0f, 1.0f, -1.0f}, {1.0f, 1.0f}},

        {{-1.0f, -1.0f, -1.0f}, {0.66f, 0.0f}},
        {{-1.0f, -1.0f, 1.0f}, {1.0f, 0.0f}},
        {{-1.0f, 1.0f, -1.0f}, {0.66f, 0.5f}},
        {{-1.0f, 1.0f, 1.0f}, {1.0f, 0.5f}},
        {{-1.0f, -1.0f, -1.0f}, {0.33f, 0.0f}},
        {{1.0f, -1.0f, -1.0f}, {0.66f, 0.0f}},
        {{-1.0f, -1.0f, 1.0f}, {0.33f, 0.5f}},
        {{1.0f, -1.0f, 1.0f}, {0.66f, 0.5f}},
        {{-1.0f, 1.0f, 1.0f}, {0.33f, 0.5f}},
        {{1.0f, 1.0f, 1.0f}, {0.66f, 0.5f}},
        {{-1.0f, 1.0f, -1.0f}, {0.33f, 1.0f}},
        {{1.0f, 1.0f, -1.0f}, {0.66f, 1.0f}}};

    std::vector<GLushort> cubeIndices = {
        0, 1, 2, 3, 3,
        4, 4, 5, 6, 7, 7,
        8, 8, 9, 10, 11, 11,
        12, 12, 13, 14, 15, 15,
        16, 16, 17, 18, 19, 19,
        20, 20, 21, 22, 23};

    return true;
}

void Mesh::draw(QOpenGLShaderProgram &program)
{
    QOpenGLVertexArrayObject::Binder vaoBinder(m_vao.get());
    m_arrayBuf->bind();
    m_indexBuf->bind();
    m_mat->bindTexture(program);

    // int vertexLocation = program.attributeLocation("a_position");
    int vertexLocation = 0;
    program.enableAttributeArray(vertexLocation);
    program.setAttributeBuffer(vertexLocation, GL_FLOAT, 0, 3, sizeof(m_vertices[0]));

    int texture_coordinate_location = 1;
    program.enableAttributeArray(texture_coordinate_location);
    program.setAttributeBuffer(texture_coordinate_location, GL_FLOAT, offsetof(VertexData, colorTextCoord), 2, sizeof(m_vertices[0]));

    int normal_location = 2;
    program.enableAttributeArray(normal_location);
    program.setAttributeBuffer(normal_location, GL_FLOAT, offsetof(VertexData, normal), 3, sizeof(m_vertices[0]));

    glDrawElements(GL_TRIANGLES, m_indices.size(), GL_UNSIGNED_INT, nullptr);

    m_mat->releaseTexture();
}
