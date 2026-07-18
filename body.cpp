#include "body.h"

#include <cmath>
#include <iostream>
#include <stdexcept>

namespace pt = boost ::property_tree;
namespace po = boost::program_options;

namespace
{
#ifndef SOLAR_SYSTEM_RESOURCE_DIR
#define SOLAR_SYSTEM_RESOURCE_DIR "../resources"
#endif

Eigen::Vector3d readVector3(const pt::ptree &tree, const std::string &key)
{
    const auto values = tree.get_child_optional(key);
    if (!values || values->size() != 3)
        throw std::runtime_error("Field '" + key + "' must contain exactly 3 numbers");

    Eigen::Vector3d result;
    auto value = values->begin();
    for (Eigen::Index index = 0; index < 3; ++index, ++value)
        result[index] = value->second.get_value<double>();

    if (!result.allFinite())
        throw std::runtime_error("Field '" + key + "' contains a non-finite value");
    return result;
}

Eigen::Quaterniond readQuaternion(const pt::ptree &tree, const std::string &key)
{
    const auto values = tree.get_child_optional(key);
    if (!values || values->size() != 4)
        throw std::runtime_error("Field '" + key + "' must contain exactly 4 numbers");

    auto value = values->begin();
    const double w = (value++)->second.get_value<double>();
    const double x = (value++)->second.get_value<double>();
    const double y = (value++)->second.get_value<double>();
    const double z = value->second.get_value<double>();
    Eigen::Quaterniond result(w, x, y, z);
    if (!result.coeffs().allFinite() || result.norm() <= 0.0)
        throw std::runtime_error("Field '" + key + "' contains an invalid quaternion");
    return result.normalized();
}

std::string modelResourcePath(const std::string &configuredPath)
{
    std::string normalized = std::filesystem::path(configuredPath).generic_string();
    const std::string marker = "models/";
    const std::size_t markerPosition = normalized.find(marker);
    if (markerPosition == std::string::npos)
        throw std::runtime_error("Model path must point inside the resources/models directory: " + configuredPath);

    return (std::filesystem::path(SOLAR_SYSTEM_RESOURCE_DIR) /
            std::filesystem::path(normalized.substr(markerPosition))).lexically_normal().string();
}
}

Body::Body(QOpenGLContext *context) : ctx(context)
{
}

Body::Body(QOpenGLContext *context, std::string filename, std::string objectName) : ctx(context), name(objectName)
{
    pt::ptree settingsTree;
    read_json(filename, settingsTree);

    m_KinematicParametrs.postition = readVector3(settingsTree, "position");
    m_KinematicParametrs.velocity = readVector3(settingsTree, "velocity");
    m_KinematicParametrs.orientation = readQuaternion(settingsTree, "quaternion");
    m_KinematicParametrs.angularVelocity = readVector3(settingsTree, "angularVelocity");
    scale = settingsTree.get_child_optional("visualScale")
                ? readVector3(settingsTree, "visualScale")
                : readVector3(settingsTree, "scale");

    mass = settingsTree.get<double>("mass");
    if (!std::isfinite(mass) || mass <= 0.0)
        throw std::runtime_error("Field 'mass' must be a positive finite number");

    m_castsShadows = settingsTree.get<bool>("castsShadows");
    const std::string modelPath = modelResourcePath(settingsTree.get<std::string>("modelPath"));
    if (!ImportModel(modelPath))
        throw std::runtime_error("Unable to import model for body '" + name + "': " + modelPath);
}

Body::Body(Body &&body)
{
    mass = body.mass;
    m_J = std::move(body.m_J);
    scale = std::move(body.scale);
    m_KinematicParametrs = std::move(body.m_KinematicParametrs);
    m_meshes = std::move(body.m_meshes);
    m_castsShadows = body.m_castsShadows;
    m_modelBoundingRadius = body.m_modelBoundingRadius;
    name = std::move(body.name);

    ctx = body.ctx;
    body.ctx = nullptr;
}

Body &Body::operator=(Body &&body)
{
    mass = body.mass;
    m_J = std::move(body.m_J);
    scale = std::move(body.scale);
    m_KinematicParametrs = std::move(body.m_KinematicParametrs);
    m_meshes = std::move(body.m_meshes);
    m_castsShadows = body.m_castsShadows;
    m_modelBoundingRadius = body.m_modelBoundingRadius;
    name = std::move(body.name);

    ctx = body.ctx;
    body.ctx = nullptr;
    return *this;
}

Body::Body(const Body &body) : m_meshes(body.m_meshes)
{
    mass = body.mass;
    m_J = body.m_J;
    scale = (body.scale);
    m_KinematicParametrs = body.m_KinematicParametrs;
    m_castsShadows = body.m_castsShadows;
    m_modelBoundingRadius = body.m_modelBoundingRadius;
    name = body.name;

    ctx = body.ctx;
}

Body &Body::operator=(const Body &body)
{
    mass = body.mass;
    m_J = body.m_J;
    scale = (body.scale);
    m_KinematicParametrs = body.m_KinematicParametrs;
    m_meshes = body.m_meshes;
    m_castsShadows = body.m_castsShadows;
    m_modelBoundingRadius = body.m_modelBoundingRadius;
    name = body.name;

    ctx = body.ctx;
    return *this;
}

Body::~Body()
{
}

void Body::draw(QOpenGLShaderProgram &program, RenderType type, double distanceScale, double bodyScale)
{
    if (!m_castsShadows && type == RenderType::SHADOW)
        return;

    if (type == RenderType::NORMAL)
        program.setUniformValue("isLightSource", name == "Sun");

    Eigen::Matrix4f m_matrix = getBodyMatrix(distanceScale, bodyScale).transpose();
    QMatrix4x4 m_matrixQt(m_matrix.data());
    program.setUniformValue("world_matrix", m_matrixQt);

    for (auto &&mesh : m_meshes)
        mesh.draw(program);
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
    Eigen::Affine3d bodyMatrix;
    bodyMatrix.setIdentity();
    bodyMatrix.translate(m_KinematicParametrs.postition * distanceScale);
    bodyMatrix.rotate(m_KinematicParametrs.orientation);
    bodyMatrix.scale(scale * bodyScale);

    return bodyMatrix.matrix().cast<float>();
}

double Body::getRenderBoundingRadius(double bodyScale) const
{
    std::scoped_lock guard(m_mtx);
    return m_modelBoundingRadius * scale.cwiseAbs().maxCoeff() * std::abs(bodyScale);
}

bool Body::ImportModel(std::string pFile)
{
    Assimp::Importer importer;
    std::filesystem::path path_to_file(pFile);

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
        Mesh mesh(ctx);
        int32_t materialIndex = scene_->mMeshes[k]->mMaterialIndex;
        mesh.m_mat = materials[materialIndex];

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
            m_modelBoundingRadius = std::max(
                m_modelBoundingRadius, static_cast<double>(vertex.position.norm()));
            mesh.m_vertices.push_back(vertex);
        }

        for (uint32_t i = 0; i < scene_->mMeshes[k]->mNumFaces; i++)
        {
            for (uint32_t j = 0; j < scene_->mMeshes[k]->mFaces[i].mNumIndices; j++)
            {
                mesh.m_indices.push_back(scene_->mMeshes[k]->mFaces[i].mIndices[j]);
            }
        }

        mesh.m_arrayBuf->bind();
        mesh.m_arrayBuf->allocate(mesh.m_vertices.data(), mesh.m_vertices.size() * sizeof(mesh.m_vertices[0]));

        mesh.m_indexBuf->bind();
        mesh.m_indexBuf->allocate(mesh.m_indices.data(), mesh.m_indices.size() * sizeof(mesh.m_indices[0]));

        m_meshes.push_back(std::move(mesh));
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
