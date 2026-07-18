#include "glsimulation.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <stdexcept>

namespace pt = boost ::property_tree;
namespace po = boost::program_options;

namespace
{
#ifndef SOLAR_SYSTEM_RESOURCE_DIR
#define SOLAR_SYSTEM_RESOURCE_DIR "../resources"
#endif

std::string resourcePath(const std::filesystem::path &relativePath)
{
    return (std::filesystem::path(SOLAR_SYSTEM_RESOURCE_DIR) / relativePath).lexically_normal().string();
}
}

GlSimulation::GlSimulation(QWidget *parent) : QOpenGLWidget(parent)
{
    _world = std::make_shared<World>();
    try
    {
        readSettings(resourcePath("settings/Settings.json"));
    }
    catch (const std::exception &error)
    {
        std::cerr << "Unable to load Settings.json; using built-in defaults: "
                  << error.what() << '\n';
        _cam.setTranslationCam(_initialCameraPosition);
        _cam.setCamRotation(_initialCameraRotation);
        _cam.setScaleCam(_initialCameraScale);
        setTimeScale(_initialScales.time);
        setDistanceScale(_initialScales.orbitalDistance);
        setBodyScale(_initialScales.body);
        setSunScale(_initialScales.sun);
        setSmallObjectScale(_initialScales.smallObject);
    }
    {
        std::scoped_lock(_pressedKeyMutex);
        _PressedKey[Qt::Key_W] = false;
        _PressedKey[Qt::Key_S] = false;
        _PressedKey[Qt::Key_A] = false;
        _PressedKey[Qt::Key_D] = false;
        _PressedKey[Qt::Key_Shift] = false;
        _PressedKey[Qt::Key_Space] = false;
        _PressedKey[Qt::Key_Q] = false;
        _PressedKey[Qt::Key_E] = false;
    }
    setFocusPolicy(Qt::StrongFocus);
    setMouseTracking(true);
}

GlSimulation::~GlSimulation()
{
    _isPaintThreadRun.store(false, std::memory_order_relaxed);
    if (_paintThreadHandle.joinable())
        _paintThreadHandle.join();

    if (context())
        makeCurrent();
}

const GlSimulation::ScaleSettings &GlSimulation::initialScaleSettings() const
{
    return _initialScales;
}

void GlSimulation::setTimeScale(double scale)
{
    _world->setTimeScale(scale);
}

void GlSimulation::setDistanceScale(double scale)
{
    if (!std::isfinite(scale))
        scale = 1.0;
    _distanceScale = std::clamp(scale, 1.0e-4, 1.0);
    update();
}

void GlSimulation::setBodyScale(double scale)
{
    if (!std::isfinite(scale))
        scale = 1.0;
    _bodyScale = std::clamp(scale, 0.1, 1000.0);
    update();
}

void GlSimulation::setSunScale(double scale)
{
    if (!std::isfinite(scale))
        scale = 1.0;
    _sunScale = std::clamp(scale, 0.01, 100.0);
    update();
}

void GlSimulation::setSmallObjectScale(double scale)
{
    if (!std::isfinite(scale))
        scale = 1.0;
    _smallObjectScale = std::clamp(scale, 0.01, 10000.0);
    update();
}

void GlSimulation::resetCamera()
{
    _resetCameraMotion.store(true, std::memory_order_relaxed);
    _cam.setTranslationCam(_initialCameraPosition);
    _cam.setCamRotation(_initialCameraRotation);
    _cam.setScaleCam(_initialCameraScale);
    _lastFollowPosition = Eigen::Vector3d::Zero();
    _hasFollowPosition = false;
    update();
}

double GlSimulation::renderScaleFor(const Body &body) const
{
    if (body.getName() == "Sun")
        return _sunScale;
    if (body.getName() == "Cubesat6u")
        return _smallObjectScale;
    return _bodyScale;
}

float GlSimulation::shadowFarPlane() const
{
    const double requiredRange = std::max({100.0,
                                           800000.0 * _distanceScale,
                                           5.0 * _bodyScale,
                                           120.0 * _sunScale,
                                           _smallObjectScale});
    return static_cast<float>(std::clamp(requiredRange, 100.0, 1000000.0));
}

void GlSimulation::initializeGL()
{
    initializeOpenGLFunctions();
    _renderingReady = false;

    _shadowMapTechPtr = std::make_unique<PointShadowMapTech>(context());

    const bool bodyShaderReady = createShaderProgramFromFiles(
        _shaderProgrammBody,
        resourcePath("shaders/Body/vertex_shader.vert"),
        resourcePath("shaders/Body/fragment_shader.frag"));
    const bool shadowShaderReady = createShaderProgramFromFiles(
        _shadowMapTechPtr->_shaderProgramTechMap,
        resourcePath("shaders/shadowMapGeneratorPointLight/shadow_map_vertex.vert"),
        resourcePath("shaders/shadowMapGeneratorPointLight/shadow_map_geometry.geom"),
        resourcePath("shaders/shadowMapGeneratorPointLight/shadow_map_frag.frag"));
    if (!bodyShaderReady || !shadowShaderReady)
    {
        std::cerr << "Unable to initialize shader programs\n";
        return;
    }

    _shadowMapTechPtr->set_FarNear(0.01f, shadowFarPlane());

    if (!_shadowMapTechPtr->Init(size().width(), size().height()))
    {
        std::cerr << "Unable to initialize point shadow mapping\n";
        return;
    }

    try
    {
        readBodiesFromJson(resourcePath("settings/BodiesList.json"));
    }
    catch (const std::exception &error)
    {
        std::cerr << "Unable to load simulation bodies: " << error.what() << '\n';
        return;
    }

    glClearDepth(1.f);
    glClearColor(0.0f, 0.0f, 0.0f, 0.f);
    glEnable(GL_DEPTH_TEST);
    glDepthMask(GL_TRUE);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

    _renderingReady = true;
    _world->StartSimulations();
    _paintThreadHandle = std::thread(&GlSimulation::paintThreadfoo, this);
}

void GlSimulation::paintGL()
{
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    if (!_renderingReady)
        return;

    for (const auto &body : _world->_bodies)
    {
        if (body.getName() != "Sun")
            continue;

        const Eigen::Vector3d followPosition = body.getBodyPosition() * _distanceScale;
        if (_hasFollowPosition)
            _cam.TranslateCam(_lastFollowPosition - followPosition);

        _lastFollowPosition = followPosition;
        _hasFollowPosition = true;
        break;
    }

    //--- Prepe data
    Eigen::Matrix4f viewMat = _cam.getCameraMatrix().cast<float>();
    Eigen::Matrix4f projectMat = _cam.getProjetionMatrix().cast<float>();
    Eigen::Vector3f camPos = _cam.getTranslation().cast<float>();

    Eigen::Affine3f LightTransform;
    LightTransform.setIdentity();
    LightTransform.translate(Eigen::Vector3f::Zero());
    Eigen::Matrix4f lightMatrix = LightTransform.matrix();

    //--- Creating shadow map
    const float currentShadowFarPlane = shadowFarPlane();
    _shadowMapTechPtr->set_FarNear(0.01f, currentShadowFarPlane);
    _shadowMapTechPtr->prepeBeforeGeneratingShadowMap();
    _shadowMapTechPtr->setMatrixes(lightMatrix, projectMat);

    for (auto &body : _world->_bodies)
    {
        body.draw(_shadowMapTechPtr->_shaderProgramTechMap, Body::RenderType::SHADOW,
                  _distanceScale, renderScaleFor(body));
    }
    // return;
    glBindFramebuffer(GL_FRAMEBUFFER, defaultFramebufferObject());

    //---Draw body
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glViewport(0, 0, size().width(), size().height());
    _shaderProgrammBody.bind();

    //---Set Common Variable
    int shadowMapLocation = _shaderProgrammBody.uniformLocation("PointShadowMap");
    int shadowMapTexutreUnit = 13;
    if (shadowMapLocation >= 0)
    {
        glUniform1i(shadowMapLocation, shadowMapTexutreUnit);
        _shadowMapTechPtr->_shadowMapFBO->BindForReading(GL_TEXTURE0 + shadowMapTexutreUnit);
    }

    int far_planeLocaction_BodyShader = _shaderProgrammBody.uniformLocation("far_plane");
    if (far_planeLocaction_BodyShader >= 0)
    {
        glUniform1f(far_planeLocaction_BodyShader, _cam.getCamParametrs().far_plane);
    }

    int shadowFarPlaneLocation = _shaderProgrammBody.uniformLocation("shadowFarPlane");
    if (shadowFarPlaneLocation >= 0)
        glUniform1f(shadowFarPlaneLocation, currentShadowFarPlane);

    int near_planeLocaction_BodyShader = _shaderProgrammBody.uniformLocation("near_plane");
    if (near_planeLocaction_BodyShader >= 0)
    {
        glUniform1f(near_planeLocaction_BodyShader, _cam.getCamParametrs().near_plane);
    }

    int lightMatrixLocaction_BodyShader = _shaderProgrammBody.uniformLocation("light_matrix");
    if (lightMatrixLocaction_BodyShader >= 0)
    {
        glUniformMatrix4fv(lightMatrixLocaction_BodyShader, 1, GL_FALSE, (const GLfloat *)lightMatrix.data());
    }

    int viewMatrixLocaction = _shaderProgrammBody.uniformLocation("view_matrix");
    if (viewMatrixLocaction >= 0)
    {
        glUniformMatrix4fv(viewMatrixLocaction, 1, GL_FALSE, (const GLfloat *)viewMat.data());
    }

    int projectiveMatrixLocaction_BodyShader = _shaderProgrammBody.uniformLocation("projective_matrix");
    if (projectiveMatrixLocaction_BodyShader >= 0)
    {
        glUniformMatrix4fv(projectiveMatrixLocaction_BodyShader, 1, GL_FALSE, (const GLfloat *)projectMat.data());
    }

    int camMatrixLocaction = _shaderProgrammBody.uniformLocation("camPosition");
    if (camMatrixLocaction >= 0)
    {
        glUniform3fv(camMatrixLocaction, 1, camPos.data());
    }

    for (auto &body : _world->_bodies)
    {
        body.draw(_shaderProgrammBody, Body::RenderType::NORMAL,
                  _distanceScale, renderScaleFor(body));
    }
}

void GlSimulation::paintThreadfoo()
{
    using namespace std::literals::chrono_literals;

    Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
    auto previousFrame = std::chrono::steady_clock::now();

    while (_isPaintThreadRun.load(std::memory_order_relaxed))
    {
        const auto currentFrame = std::chrono::steady_clock::now();
        const double deltaSeconds = std::clamp(
            std::chrono::duration<double>(currentFrame - previousFrame).count(), 0.0, 0.1);
        previousFrame = currentFrame;

        Eigen::Vector3d direction = Eigen::Vector3d::Zero();
        double rotationDirection = 0.0;
        {
            std::scoped_lock(_pressedKeyMutex);

            if (_PressedKey[Qt::Key_W] == true)
                direction.z() += 1.0;
            if (_PressedKey[Qt::Key_S] == true)
                direction.z() -= 1.0;
            if (_PressedKey[Qt::Key_A] == true)
                direction.x() += 1.0;
            if (_PressedKey[Qt::Key_D] == true)
                direction.x() -= 1.0;
            if (_PressedKey[Qt::Key_Shift] == true)
                direction.y() += 1.0;
            if (_PressedKey[Qt::Key_Space] == true)
                direction.y() -= 1.0;
            if (_PressedKey[Qt::Key_Q] == true)
                rotationDirection += 1.0;
            if (_PressedKey[Qt::Key_E] == true)
                rotationDirection -= 1.0;
        }

        if (_resetCameraMotion.exchange(false, std::memory_order_relaxed))
            velocity.setZero();

        if (direction.squaredNorm() > 0.0)
        {
            direction.normalize();
            velocity += direction * _cameraAcceleration * deltaSeconds;
            if (velocity.norm() > _cameraMaxSpeed)
                velocity = velocity.normalized() * _cameraMaxSpeed;
        }
        else
        {
            velocity *= std::exp(-_cameraDamping * deltaSeconds);
            if (velocity.squaredNorm() < 1.0e-6)
                velocity.setZero();
        }

        _cam.TranslateCam(velocity * deltaSeconds);

        if (rotationDirection != 0.0)
        {
            const double angle = rotationDirection * _cameraRotationSpeed * deltaSeconds * M_PI / 180.0;
            _cam.rotateCam(Eigen::Quaterniond(Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitZ())));
        }

        QMetaObject::invokeMethod(this, [this]() { update(); }, Qt::QueuedConnection);
        std::this_thread::sleep_for(15ms);
    }
}

void GlSimulation::keyPressEvent(QKeyEvent *event)
{
    if (event->isAutoRepeat())
        return;
    std::scoped_lock(_pressedKeyMutex);
    int key = event->key();
    _PressedKey[key] = true;
}

void GlSimulation::keyReleaseEvent(QKeyEvent *event)
{
    if (event->isAutoRepeat())
        return;
    std::scoped_lock(_pressedKeyMutex);
    int key = event->key();
    _PressedKey[key] = false;
}

void GlSimulation::mouseMoveEvent(QMouseEvent *event)
{
    const auto buttons = event->buttons();
    if (buttons.testFlag(Qt::RightButton))
    {
        const QPointF position = event->position();
        Eigen::Vector2d vec(position.x(), position.y());
        // vec.normalize();
        _cam.rotateCam(vec);
    }
}

void GlSimulation::mousePressEvent(QMouseEvent *event)
{

    const auto buttons = event->buttons();
    if (buttons.testFlag(Qt::RightButton))
    {
        const QPointF position = event->position();
        Eigen::Vector2d vec(position.x(), position.y());
        _cam.StartRotation(vec);
    }
}

void GlSimulation::mouseReleaseEvent(QMouseEvent *event)
{
}

bool GlSimulation::createShaderProgramFromFiles(QOpenGLShaderProgram &shaderProgramm_, std::string vertesShaderPath, std::string fragmentShaderPath)
{
    QOpenGLShader vertexShader(QOpenGLShader::Vertex);
    QOpenGLShader fragmentShader(QOpenGLShader::Fragment);

    if (!vertexShader.compileSourceFile(vertesShaderPath.c_str()))
    {
        std::cerr << "Vertex shader compilation failed (" << vertesShaderPath << "): "
                  << vertexShader.log().toStdString() << '\n';
        return false;
    }

    if (!fragmentShader.compileSourceFile(fragmentShaderPath.c_str()))
    {
        std::cerr << "Fragment shader compilation failed (" << fragmentShaderPath << "): "
                  << fragmentShader.log().toStdString() << '\n';
        return false;
    }

    if (!shaderProgramm_.addShader(&vertexShader))
    {
        std::cerr << shaderProgramm_.log().toStdString() << '\n';
        return false;
    }

    if (!shaderProgramm_.addShader(&fragmentShader))
    {
        std::cerr << shaderProgramm_.log().toStdString() << '\n';
        return false;
    }

    if (!shaderProgramm_.link())
    {
        std::cerr << "Shader program link failed: " << shaderProgramm_.log().toStdString() << '\n';
        return false;
    }
    return true;
}

bool GlSimulation::createShaderProgramFromFiles(QOpenGLShaderProgram &shaderProgramm_, std::string vertesShaderPath, std::string geometryShaderPath, std::string fragmentShaderPath)
{
    QOpenGLShader vertexShader(QOpenGLShader::Vertex);
    QOpenGLShader geometryShader(QOpenGLShader::Geometry);
    QOpenGLShader fragmentShader(QOpenGLShader::Fragment);

    if (!vertexShader.compileSourceFile(vertesShaderPath.c_str()))
    {
        std::cerr << "Vertex shader compilation failed (" << vertesShaderPath << "): "
                  << vertexShader.log().toStdString() << '\n';
        return false;
    }

    if (!geometryShader.compileSourceFile(geometryShaderPath.c_str()))
    {
        std::cerr << "Geometry shader compilation failed (" << geometryShaderPath << "): "
                  << geometryShader.log().toStdString() << '\n';
        return false;
    }

    if (!fragmentShader.compileSourceFile(fragmentShaderPath.c_str()))
    {
        std::cerr << "Fragment shader compilation failed (" << fragmentShaderPath << "): "
                  << fragmentShader.log().toStdString() << '\n';
        return false;
    }

    if (!shaderProgramm_.addShader(&vertexShader))
    {
        std::cerr << shaderProgramm_.log().toStdString() << '\n';
        return false;
    }

    if (!shaderProgramm_.addShader(&geometryShader))
    {
        std::cerr << shaderProgramm_.log().toStdString() << '\n';
        return false;
    }

    if (!shaderProgramm_.addShader(&fragmentShader))
    {
        std::cerr << shaderProgramm_.log().toStdString() << '\n';
        return false;
    }

    if (!shaderProgramm_.link())
    {
        std::cerr << "Shader program link failed: " << shaderProgramm_.log().toStdString() << '\n';
        return false;
    }
    return true;
}

void GlSimulation::readBodiesFromJson(std::string jsonName)
{
    pt::ptree bodyList;
    read_json(jsonName, bodyList);

    const auto bodies = bodyList.get_child_optional("bodies");
    if (!bodies)
        throw std::runtime_error("BodiesList.json does not contain a 'bodies' array");

    for (const auto &body : *bodies)
    {
        const auto name = body.second.get_optional<std::string>("name");
        const auto configuredPath = body.second.get_optional<std::string>("jsonPath");
        if (!name || name->empty() || !configuredPath || configuredPath->empty())
            throw std::runtime_error("Each body entry must contain non-empty 'name' and 'jsonPath' fields");

        const std::filesystem::path settingsFile(*configuredPath);
        Body newElement(context(), resourcePath(std::filesystem::path("settings") / settingsFile.filename()), *name);
        _world->_bodies.emplace_back(std::move(newElement));
    }

    if (_world->_bodies.empty())
        throw std::runtime_error("BodiesList.json contains no bodies");
}

void GlSimulation::readSettings(std::string jsonName)
{
    pt ::ptree settingsTree;

    try
    {
        read_json(jsonName, settingsTree);
    }
    catch (pt ::json_parser_error &e)
    {
        std ::cout << "Failed to parse the json string.\n"
                   << e.what();
        throw;
    }
    catch (...)
    {
        std ::cout << "Failed !!!\n";
        throw;
    }
    const auto readVector3 = [&settingsTree](const std::string &path, const Eigen::Vector3d &fallback) {
        const auto values = settingsTree.get_child_optional(path);
        if (!values || values->size() != 3)
            return fallback;

        Eigen::Vector3d result;
        auto value = values->begin();
        for (Eigen::Index index = 0; index < 3; ++index, ++value)
            result[index] = value->second.get_value<double>();
        return result.allFinite() ? result : fallback;
    };

    _initialCameraPosition = readVector3("camera.position", _initialCameraPosition);
    _initialCameraScale = readVector3("camera.scale", _initialCameraScale);
    _cam.setFieldOfView(settingsTree.get("camera.fovDegrees", _cam.getCamParametrs().fov));

    if (const auto rotation = settingsTree.get_child_optional("camera.rotation");
        rotation && rotation->size() == 4)
    {
        auto value = rotation->begin();
        const double w = (value++)->second.get_value<double>();
        const double x = (value++)->second.get_value<double>();
        const double y = (value++)->second.get_value<double>();
        const double z = value->second.get_value<double>();
        const Eigen::Quaterniond parsedRotation(w, x, y, z);
        if (parsedRotation.coeffs().allFinite() && parsedRotation.norm() > 0.0)
            _initialCameraRotation = parsedRotation.normalized();
    }

    _initialScales.time = settingsTree.get("scales.time", _initialScales.time);
    _initialScales.orbitalDistance = settingsTree.get("scales.orbitalDistance", _initialScales.orbitalDistance);
    _initialScales.body = settingsTree.get("scales.body", _initialScales.body);
    _initialScales.sun = settingsTree.get("scales.sun", _initialScales.sun);
    _initialScales.smallObject = settingsTree.get("scales.smallObject", _initialScales.smallObject);
    _cameraAcceleration = std::max(0.0, settingsTree.get("camera.movement.acceleration", _cameraAcceleration));
    _cameraMaxSpeed = std::max(0.0, settingsTree.get("camera.movement.maxSpeed", _cameraMaxSpeed));
    _cameraDamping = std::max(0.0, settingsTree.get("camera.movement.damping", _cameraDamping));
    _cameraRotationSpeed = std::max(
        0.0, settingsTree.get("camera.movement.rotationSpeedDegrees", _cameraRotationSpeed));

    _cam.setTranslationCam(_initialCameraPosition);
    _cam.setCamRotation(_initialCameraRotation);
    _cam.setScaleCam(_initialCameraScale);
    setTimeScale(_initialScales.time);
    setDistanceScale(_initialScales.orbitalDistance);
    setBodyScale(_initialScales.body);
    setSunScale(_initialScales.sun);
    setSmallObjectScale(_initialScales.smallObject);
}

void GlSimulation::resizeGL(int width, int height)
{
    _cam.setAspectRatio(static_cast<float>(width) / static_cast<float>(height));
    _shadowMapTechPtr->resize(width, height);
    glViewport(0, 0, GLint(width), GLint(height));

    // std::cerr << "Resize. " << size().width() << " " << size().height() << "\n";
}
